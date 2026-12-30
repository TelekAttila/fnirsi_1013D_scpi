//----------------------------------------------------------------------------------------------------------------------------------
//v1.01c5: the protocol decoder moved from test.c (its code from v1.01a2 to v1.01c4, unchanged): I2C / UART / SPI / 1-Wire / LIN
//decoders, CAN button (no decoder yet), labels above the trace, List, Save / Load / CSV, decoder window, chip files
//(\chips\i2c, \chips\ow, \chips\spi), decoder settings words. The history comments of the versions are kept as they were.
#include "types.h"
#include "menu.h"
#include "test.h"
#include "scope_functions.h"
#include "statemachine.h"
#include "touchpanel.h"
#include "timer.h"
#include "fpga_control.h"
#include "spi_control.h"
#include "sd_card_interface.h"
#include "display_lib.h"
#include "ff.h"
#include "DS3231.h"

#include "usb_interface.h"
#include "variables.h"

#include "sin_cos_math.h"
#include "ref_and_math.h"     //v1.00z7
#include "spectrum.h"     //v1.01f7: spectrum_is_active (the CTRL Decode button)
#include "bode.h"         //v1.01f7: bode_is_active

//sinx
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

//endsinx

  #include <stdint.h>
#include <stddef.h>  // Pre definíciu size_t

#include <string.h>
//----------------------------------------------------------------------------------------------------------------------------------
#include "decoder.h"


//----------------------------------------------------------------------------------------------------------------------------------
//v1.01a2: I2C decoder, stage 1. A layer of the scope view (normal time base, not X-Y, not roll / spectrum / Bode): SDA
//on CH1, SCL on CH2, both enabled. The record (the trace buffers as shown, also a saved waveform) is made digital per
//channel with a hysteresis around the middle of its min / max (50 %, more than 20 codes peak to peak needed), then:
//START / repeated START = SDA falls while SCL is high, STOP = SDA rises while SCL is high, a bit = SDA at the rising edge
//of SCL, 8 bits MSB first and the ACK bit (low = ACK) make a byte; the first byte after a START is the address (7 bit
//and R/W). Bytes before the first START in the record are skipped. Labels above the SDA trace: S (green), P (red),
//a box per byte with its value in hex (address orange with W / R, data blue, a NAK in red). A short tap on the labels
//opens the list of transactions (scope_i2c_list). Switched by "Decode I2C" in the channel menu (saved with the
//settings). Thresholds, 10 bit addresses, HEX / DEC follow in the next stage.

#define I2C_MAX_EV      600
#define I2C_EV_START    0
#define I2C_EV_RESTART  1
#define I2C_EV_STOP     2
#define I2C_EV_BYTE     3

typedef struct
{
  uint8 type;
  uint8 value;
  uint8 ack;          //1 ACK, 0 NAK
  uint8 addr;         //1: the address byte of a transaction, 2 (v1.01a3): the second byte of a 10 bit address
  uint16 a10;         //v1.01a3: the 10 bit address (addr = 2, or addr = 1 of a 10 bit read)
  int32 i0, i1;       //sample index: the event (S / P) or the first bit and the ACK bit (byte)
  uint8  line;        //v1.01b1: UART: 0 TX (CH1), 1 RX (CH2)
  uint8  flags;       //v1.01b1: UART bit 0 parity error, bit 1 framing error; SPI word bit 0 incomplete
  uint16 v16;         //v1.01b1: SPI word value (8 / 16 bit), UART value; bits of an incomplete SPI word in a10
  uint16 chk;         //v1.01b4: the right check value: LIN checksum (low byte classic, high byte enhanced), 1-Wire CRC
} I2CEVENT;

//v1.01b1: UART and SPI decoders next to I2C (the same layer, list and window). UART: TX on CH1, RX on CH2, both
//decoded (a channel switched off is skipped), baud rate from a list, 7 / 8 data bits, parity N / E / O, 1 / 2 stop
//bits, normal or inverted idle, LSB first; at least 3 samples per bit. SPI: SCLK on CH1, one data line on CH2 (MOSI,
//MISO or SDIO of 3 wire SPI), no CS: a frame ends where the clock pauses for more than 4 typical clock periods; mode
//0..3 (CPOL / CPHA: the data taken at the rising edge in modes 0 and 3, at the falling one in 1 and 2), MSB or LSB
//first, 8 or 16 bit words.
#define DEC_I2C         0
#define DEC_UART        1
#define DEC_SPI         2
#define DEC_EV_UART     4
#define DEC_EV_SPIFRAME 5
#define DEC_EV_SPIWORD  6
//v1.01b2: 1-Wire and LIN, on CH1 (CH2 with Swap)
#define DEC_1WIRE       3
#define DEC_LIN         4
//#define DEC_PROTOS      5
//v1.01c3: CAN as the 6th protocol (protocol bits 1..0 + 11 of word 117: 5 = bits 01 + bit 11); no decoder yet (v1.01c5)
#define DEC_CAN         5
//#define DEC_PROTOS      6
//v1.01c9: DMX512 as the 7th protocol (6 = bits 10 + bit 11 of word 117; at start 3 bits: 7 = DMX)
#define DEC_DMX         6
//#define DEC_PROTOS      7
//v1.01d2: WS2812 (NeoPixel) as the 8th protocol (only in the decoder sector 711; at start 0 last, 1..8)
#define DEC_WS          7
//#define DEC_PROTOS      8
#define DEC_IR          8      //v1.01d7: IR remote control (NEC, NEC Ext, RC5, RC6, Samsung, Sony)
#define DEC_PROTOS      9
#define DEC_EV_IRFRAME  17     //v1.01d7: an IR frame: line the protocol (IRP_*), v16 the address, a10 the command, ack /
                               //addr the bits of the address / command, value the RC5 / RC6 toggle or the Sony 20 bit
                               //extension, chk the bits got; flags IR_FL_*. Unknown: v16 / a10 the first mark / space in
                               //us, chk the marks
#define DEC_EV_IRPULSE  18     //v1.01d7: Off: a mark: v16 its length in us, a10 the space after it in us (0xFFFF longer or
                               //the end of the burst), chk its number in the burst
#define DEC_EV_IRBURST  19     //v1.01d7: Off: the first mark of a burst (as DEC_EV_IRPULSE)
#define DEC_EV_IRSPACE  20     //v1.01d8: Off: the space between two marks of a burst: v16 its length in us
#define IR_MARK_COLOR   0x00FF70B0     //v1.01d8: Off: the boxes of the marks (pink, a row higher) and the spaces (blue)
#define IR_SPACE_COLOR  0x0040A0FF
#define IR_FL_REPEAT    0x01   //the NEC repeat code, or the same frame again (a key held)
#define IR_FL_INV       0x02   //the inverted byte (NEC / Samsung) does not match
#define IR_FL_BITS      0x04   //a bit's timing wrong or the frame cut short
#define IR_FL_UNKNOWN   0x08   //no protocol known by its leader (or not the chosen one)
#define IR_FL_NOPREV    0x10   //a NEC repeat code without a frame before it in the record
#define IR_FL_RC5X      0x20   //RC5 with the second start bit 0 (command 64..127)
#define IR_FL_ERRORS    (IR_FL_INV | IR_FL_BITS | IR_FL_UNKNOWN)
#define IR_COLOR        0x00F08060     //v1.01d7: light coral (the button, the boxes of the frames)
#if 0     //v1.01d8: the protocols from the files of \chips\ir\protocols (below)
//The protocol of the IR decoder, chosen in the List: 0 Auto (by the leader), 1 Off (the lengths of the marks and spaces
//only), 2.. one protocol
#define IRP_AUTO        0
#define IRP_OFF         1
#define IRP_NEC         2
#define IRP_NECX        3
#define IRP_RC5         4
#define IRP_RC6         5
#define IRP_SAMSUNG     6
#define IRP_SONY        7
#define IR_CHOICES      8
static const char *const ir_proto_names[IR_CHOICES] = { "Auto", "Off", "NEC", "NEC Ext", "RC5", "RC6", "Samsung", "Sony" };
uint8  scope_ir_proto     = 0;        //v1.01d7
#endif
//v1.01d8: the IR protocols are read from the files of \chips\ir\protocols (none built in), the remote controls from
//\chips\ir (the files there). The choices: 0 Auto, 1 Off, 2.. a file (in name order). See ir_file_format v1.01d8.txt
#define IRP_AUTO        0
#define IRP_OFF         1
#define IR_MAXPROTO     16
#define IR_NFIELDS      5          //ADDR, CMD, EXT, MODE, TOGGLE
#define IRF_ADDR        0
#define IRF_CMD         1
#define IRF_EXT         2
#define IRF_MODE        3
#define IRF_TOGGLE      4
#define IR_FV           4          //variants of a field by the bit count (ADDR@15=...)
#define IR_MAXCHK       6          //INVERSE= / EQUAL= lines
#define IR_MAXFIX       4
#define IR_DISTANCE     0
#define IR_WIDTH        1
#define IR_MANCH        2
#define IR_MAXBITS      64

typedef struct
{
  uint8 start, len, nbits;         //nbits 0: for every bit count
} IRFIELD;

typedef struct
{
  uint8 a, b, len, eq;             //bits a .. a + len - 1 the inverse (eq 0) or the same (eq 1) as bits b ..; eq 2: XOR
  uint8 nsrc, src[6];              //XOR: bits a .. a + len - 1 = the XOR of the fields of len bits from src[] (Kaseikyo)
} IRCHK;

typedef struct
{
  char    name[12];                //NAME= (the first 7 characters kept in the settings)
  char    file[16];                //the file name (for "file error")
  char    err[28];                 //what is wrong in the file, empty when it is good
  uint8   coding, msb, stop, onems, nnb, nchk, nfix, ncbit;
  signed char dbl;                    //MANCHESTER: the bit of double length (RC6 toggle), -1 none
  uint16  lm, ls, rm, rs;          //LEADER= mark, space; REPEAT= mark, space (0 none)
  uint16  t0, t1, t2;              //BIT= DISTANCE: mark, space 0, space 1; WIDTH: mark 0, mark 1, space; HALF= MANCHESTER t0
  uint8   nb[4];                   //BITS= the bit counts taken
  IRFIELD f[IR_NFIELDS][IR_FV];
  uint8   nf[IR_NFIELDS];
  IRCHK   chk[IR_MAXCHK];
  uint8   fixpos[IR_MAXFIX], fixval[IR_MAXFIX];
  uint8   cbpos[2], cbshift[2], cbinv[2];     //CMDBIT= a bit added to the command (RC5X: S2 inverted as bit 6)
} IRPROTO;

#define IR_MAXREM       40
#define IR_MAXKEYS      64
#define IR_KNAME        16

typedef struct
{
  char    name[40], shortn[8], cat[12], proto[12], file[16], err[28];
  uint16  addr;
  uint8   nkeys;
  uint16  kcode[IR_MAXKEYS];
  char    kname[IR_MAXKEYS][IR_KNAME];
} IRREMOTE;

//What a frame row has besides its event (kept with the row when the List's filter takes rows away)
typedef struct
{
  uint16 ext, khz10;               //EXT field; the carrier in 0.1 kHz (0 not measured)
  uint8  mode, more;               //MODE field; other remotes with the same address (Auto)
  signed char rem, key;                //the remote (index of irr), its key; -1 none
} IRX;

static IRPROTO  irp[IR_MAXPROTO];
static uint32   irp_n = 0;
static IRREMOTE irr[IR_MAXREM];
static uint32   irr_n = 0;
static uint8    ir_files_loaded = 0;
static IRX      irx[600];          //I2C_MAX_EV
static char     ir_proto_chosen[8], ir_rem_chosen[8];     //the choices by name (saved in the settings)

uint8  scope_ir_proto     = 0;        //v1.01d7 (v1.01d8: 0 Auto, 1 Off, 2.. the files of \chips\ir\protocols)
uint8  scope_ir_rem       = 0;        //v1.01d8: 0 Auto (by the address), 1 Off, 2.. the files of \chips\ir
uint8  scope_ir_names     = 0;        //v1.01d8: the labels above the trace with the key's name
uint8  scope_ir_trig      = 0;        //v1.01d8: 0 off, 1 the address, 2 the key (address and command): RUN stops
uint8  scope_ir_trig_proto = 2;
uint16 scope_ir_trig_addr = 0;
uint16 scope_ir_trig_cmd  = 0;
#define DEC_EV_WSRESET  15     //v1.01d2: the low that latches the colours: v16 its length in samples (capped), flags
                               //WS_FL_SHORT when shorter than 50 us
#define DEC_EV_WSLED    16     //v1.01d2: one LED: value / v16 / a10 the bytes in wire order (value the first, v16 the
                               //second << 8 | the third, a10 the fourth of GRBW), chk its number from 1, line the bits
                               //got; flags WS_FL_PART when the frame ended inside it
#define WS_FL_PART      0x02
#define WS_COLOR        0x00B0F060     //v1.01d2: light green-yellow (the button, the boxes of the LEDs)
#define WS_FL_SHORT     0x04
#define WS_ORDERS       3
static const char *const ws_order_names[WS_ORDERS] = { "GRB", "RGB", "GRBW" };
uint8  scope_ws_order     = 0;        //v1.01d2: 0 GRB (WS2812, SK6812), 1 RGB (WS2811), 2 GRBW (SK6812 RGBW, 32 bits)
#define DEC_EV_DMXBREAK 13     //v1.01c9: BREAK (+ MAB): flags bit 2 BREAK short (< 88 us), bit 3 MAB short (< 8 us)
#define DEC_EV_DMXSLOT  14     //v1.01c9: a slot: v16 its number (0 the start code), value its byte; flags bit 1 framing
                               //(a stop bit low), bit 4 more than 512 slots
#define DMX_FL_FRAME    0x02
#define DMX_FL_BREAK    0x04
#define DMX_FL_MAB      0x08
#define DMX_FL_LONG     0x10
#define DMX_FL_ERRORS   (DMX_FL_FRAME | DMX_FL_BREAK | DMX_FL_MAB | DMX_FL_LONG)

uint8  scope_dmx_inv      = 0;        //v1.01c9: 0 the line as the RS-485 receiver gives it (idle high), 1 inverted
#define DEC_EV_OWRESET  7
#define DEC_EV_OWBYTE   8
#define DEC_EV_LINBREAK 9
#define DEC_EV_LINBYTE  10
//v1.01c8: CAN: the start of a frame (SOF marker) and its fields as boxes. CANFIELD addr: 0 ID (v16 the low 16 bits,
//a10 the high 13 bits; flags bit 0 extended 29 bit, bit 1 RTR), 1 DLC (value), 2 a data byte (value), 3 CRC (v16 the
//received CRC, chk the computed one), 4 ACK slot (value 1 = ACK), 5 an error where the frame broke off. Error flags of
//any field: bit 2 stuff error, bit 3 CRC wrong, bit 4 form error (delimiter / EOF not recessive), bit 5 no ACK
#define DEC_EV_CANSOF   11
#define DEC_EV_CANFIELD 12
#define CAN_F_ID        0
#define CAN_F_DLC       1
#define CAN_F_DATA      2
#define CAN_F_CRC       3
#define CAN_F_ACK       4
#define CAN_F_ERR       5
#define CAN_FL_EXT      0x01
#define CAN_FL_RTR      0x02
#define CAN_FL_STUFF    0x04
#define CAN_FL_CRC      0x08
#define CAN_FL_FORM     0x10
#define CAN_FL_NOACK    0x20
#define CAN_FL_ERRORS   (CAN_FL_STUFF | CAN_FL_CRC | CAN_FL_FORM | CAN_FL_NOACK)

#define CAN_BAUDS       10
static const uint32 can_bauds[CAN_BAUDS] = { 10000, 20000, 50000, 83333, 100000, 125000, 250000, 500000, 800000, 1000000 };

uint8  scope_can_baud     = 7;        //v1.01c8: index into can_bauds (500 kbit/s)
uint8  scope_can_inv      = 0;        //v1.01c8: 0 RX / TX of a transceiver (dominant low), 1 CAN_H single ended (dominant high)
uint8  scope_can_trig     = 0;        //v1.01c8: decoder trigger of CAN: 0 off, 1 an error, 2 the ID scope_can_trig_id
uint32 scope_can_trig_id  = 0x7DF;    //v1.01c8: bit 31 set: an extended (29 bit) ID

//v1.01c9: CAN FD: the data bit rate (after BRS), the FD bits of a DLC event in its a10, the CRC length in a10 of the CRC
//event (15, 17, 21; the received CRC: v16 + line << 16, the computed one: chk + ack << 16), value bit 0 of the CRC
//event: the stuff count was wrong
#define CAN_DBAUDS      5
static const uint32 can_dbauds[CAN_DBAUDS] = { 1000000, 2000000, 4000000, 5000000, 8000000 };
uint8  scope_can_dbaud    = 1;        //v1.01c9: index into can_dbauds (2 Mbit/s)
#define CAN_FD_FDF      0x01
#define CAN_FD_BRS      0x02
#define CAN_FD_ESI      0x04
static const uint8 can_fd_len[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };

uint8  scope_dec_swap       = 0;     //v1.01b2: the two channels' roles swapped (SDA / SCL, TX / RX, SCLK / data, line CH2)
uint8  scope_ow_overdrive   = 0;     //v1.01b2: 1-Wire overdrive timing
uint8  scope_lin_baud       = 5;     //v1.01b2: index into lin_bauds
uint8  scope_lin_ver        = 0;     //v1.01b4: LIN version of the checksum: 0 Auto (classic or enhanced), 1 LIN 1.x (classic), 2 LIN 2.x (enhanced, classic for the IDs 3C / 3D)
uint8  scope_dec_start_on   = 0;     //v1.01b2: start settings (Settings > Measure > Decoder)
uint8  scope_dec_start_proto = 0;    //0 the last one, 1.. I2C, UART, SPI, 1-Wire, LIN
uint8  scope_dec_start_auto = 0;
uint8  scope_dec_btn_on     = 0;     //v1.01b6: the Decode button of CTRL switches the decoder on (Settings > Measure > Decoder)
uint8  scope_dec_trig       = 0;     //v1.01b8: decoder trigger (I2C): 0 off, 1 a NACK, 2 the address scope_dec_trig_addr; RUN stops when found
uint8  scope_dec_trig_addr  = 0x68;
static uint8 dec_trig_hit   = 0;

#define LIN_BAUDS       7
static const uint32 lin_bauds[LIN_BAUDS] = { 1200, 2400, 4800, 9600, 10417, 19200, 20000 };

//static const char *const dec_names[DEC_PROTOS] = { "I2C", "UART", "SPI", "1-Wire", "LIN" };
//static const char *const dec_names[DEC_PROTOS] = { "I2C", "UART", "SPI", "1-Wire", "LIN", "CAN" };     //v1.01c3
//static const char *const dec_names[DEC_PROTOS] = { "I2C", "UART", "SPI", "1-Wire", "LIN", "CAN", "DMX" };     //v1.01c9
//static const char *const dec_names[DEC_PROTOS] = { "I2C", "UART", "SPI", "1-Wire", "LIN", "CAN", "DMX", "WS2812" };     //v1.01d2
static const char *const dec_names[DEC_PROTOS] = { "I2C", "UART", "SPI", "1-Wire", "LIN", "CAN", "DMX", "WS2812", "IR" };     //v1.01d7

uint8  scope_dec_proto   = DEC_I2C;
uint8  scope_uart_baud   = 5;        //index into uart_bauds
uint8  scope_uart_7bit   = 0;
uint8  scope_uart_parity = 0;        //0 none, 1 even, 2 odd
uint8  scope_uart_stop2  = 0;
uint8  scope_uart_inv    = 0;
uint8  scope_uart_view   = 0;        //v1.01e0: the List of UART: 0 the bytes, 1 lines (to CR / LF) as ASCII, 2 lines as HEX
#define DEC_EV_UARTMSG  21           //v1.01e0: the bytes of a line joined (line, i0 / i1, v16 the bytes, flags their
                                     //errors), the text in i2ct_info
uint8  scope_spi_mode    = 0;
uint8  scope_spi_lsb     = 0;
uint8  scope_spi_16      = 0;

#define UART_BAUDS      18
static const uint32 uart_bauds[UART_BAUDS] =
{
  300, 600, 1200, 2400, 4800, 9600, 14400, 19200, 38400, 57600, 115200, 230400, 250000, 460800, 500000, 921600,
  1000000, 2000000
};

static uint8  dec_err = 0;           //1: too few samples per UART bit
static int32  dec_band2_y = -1;      //UART RX / SPI data band (above CH2)

uint8 scope_i2c_enabled = 0;

//v1.01a3: decoder settings (saved with the settings): threshold automatic (50 % of each channel's swing) or manual in
//mV per channel (SDA, SCL), 10 bit addresses, values in decimal
uint8  scope_i2c_thr_auto = 1;
int32  scope_i2c_thr_mv[2] = { 1650, 1650 };
uint8  scope_i2c_addr10 = 0;
uint8  scope_i2c_dec = 0;

static I2CEVENT i2c_ev[I2C_MAX_EV];
static uint32   i2c_nev    = 0;
static int32    i2c_band_y = -1;      //screen y of the label band, -1 none drawn

static const char i2c_hexd[] = "0123456789ABCDEF";

static void i2c_hex2(char *p, uint8 v)
{
  p[0] = i2c_hexd[v >> 4];
  p[1] = i2c_hexd[v & 15];
}

//Min, max and the index of the max of a trace buffer
static void i2c_minmax(const uint8 *b, uint32 n, int32 *mn, int32 *mx, uint32 *imax)
{
  uint32 i;

  *mn = 255;
  *mx = 0;
  *imax = 0;

  for(i = 0; i < n; i++)
  {
    if(b[i] < *mn) *mn = b[i];
    if(b[i] > *mx) { *mx = b[i]; *imax = i; }
  }
}

static void i2c_add(uint8 type, int32 i0, int32 i1, uint8 value, uint8 ack, uint8 addr)
{
  if(i2c_nev >= I2C_MAX_EV)
    return;

  i2c_ev[i2c_nev].type  = type;
  i2c_ev[i2c_nev].i0    = i0;
  i2c_ev[i2c_nev].i1    = i1;
  i2c_ev[i2c_nev].value = value;
  i2c_ev[i2c_nev].ack   = ack;
  i2c_ev[i2c_nev].addr  = addr;
  i2c_ev[i2c_nev].a10   = 0;
  i2c_ev[i2c_nev].line  = 0;
  i2c_ev[i2c_nev].flags = 0;
  i2c_ev[i2c_nev].v16   = value;
  i2c_ev[i2c_nev].chk   = 0;     //v1.01b4
  i2c_nev++;
}

//v1.01a3: SCL above its upper threshold from 2 samples before to 2 samples after i
static uint32 i2c_scl_high(const uint8 *scl, uint32 n, uint32 i, int32 h)
{
  uint32 a = (i >= 2) ? (i - 2) : 0, b = ((i + 2) < n) ? (i + 2) : (n - 1), k;

  for(k = a; k <= b; k++)
    if(scl[k] <= h)
      return(0);

  return(1);
}

//v1.01a3: the voltage of a sample code in mV, as the measurements show it (scope_display_voltage, DC shift included)
static int32 i2c_code_mv(PCHANNELSETTINGS s, int32 code)
{
  PVOLTCALCDATA vcd = (PVOLTCALCDATA)&volt_calc_data[s->magnification][s->displayvoltperdiv];
  int32  v;
  double mv;
  int32  sc;

#if 0     //v1.01f1: truncated, hand tuned dc_shift_value only
  if(s->dc_shift_value)
    code += (s->dcoffset * 100) / s->dc_shift_value;

  v = ((code - 128) * s->input_calibration[s->samplevoltperdiv]) >> VOLTAGE_SHIFTER;
#endif
  //v1.01f1: the DC offset shift in 1/16 code as the measurements add it (channel_dc_shift16)
  v = (int32)(((int64)(((code - 128) << 4) + channel_dc_shift16(s)) * s->input_calibration[s->samplevoltperdiv]) >> (VOLTAGE_SHIFTER + 4));

  if(s->displayvoltperdiv != s->samplevoltperdiv)
    v = (v * vertical_scaling_factors[s->displayvoltperdiv][s->samplevoltperdiv]) / 10000;

  //scope_print_value: 2 decimals at the magnitude volt_scale (3 = m, 4 = unit)
  mv = (double)v * (double)vcd->mul_factor / 100.0;

  for(sc = vcd->volt_scale; sc > 3; sc--) mv *= 1000.0;
  for(; sc < 3; sc++) mv /= 1000.0;

  return((int32)mv);
}

//The sample code nearest to a voltage in mV
static int32 i2c_mv_code(PCHANNELSETTINGS s, int32 mv)
{
  int32 c, best = 128, d, bd = 0x7FFFFFFF;

  for(c = 0; c < 256; c++)
  {
    d = i2c_code_mv(s, c) - mv;

    if(d < 0)
      d = -d;

    if(d < bd)
    {
      bd = d;
      best = c;
    }
  }

  return(best);
}

#if 0     //v1.01b6: the labels use i2ct_num (the List formats)
//v1.01a3: a value as text, hex (2 digits) or decimal; returns the end
static char *i2c_val(char *p, uint32 v, uint32 hexdigits)
{
  if(scope_i2c_dec)
    return(scope_print_decimal(p, (int32)v, 0, 0));

  if(hexdigits > 2)
    *p++ = i2c_hexd[(v >> 8) & 15];

  i2c_hex2(p, (uint8)v);
  p[2] = 0;
  return(p + 2);
}
#endif

//Decode the record; returns 0 when there is nothing to decode (channels off, too small signals)
static uint32 i2c_decode(void)
{
  //v1.01b2: Swap: SDA on CH2, SCL on CH1
  PCHANNELSETTINGS csda = scope_dec_swap ? &scopesettings.channel2 : &scopesettings.channel1;
  PCHANNELSETTINGS cscl = scope_dec_swap ? &scopesettings.channel1 : &scopesettings.channel2;
  const uint8 *sda = csda->tracebuffer;
  const uint8 *scl = cscl->tracebuffer;
  uint32 n = fpgasettings.totalsamples, i, imax, dummy;
  int32  mn1, mx1, mn2, mx2, h1, l1, h2, l2, bits = 0, bstart = 0;
  uint8  d, c, pd, pc, inframe = 0, first = 0, byte = 0, a10hi = 0, a10next = 0;

  i2c_nev = 0;

  if(!scopesettings.channel1.enable || !scopesettings.channel2.enable || (n < 16) || (n > MAX_SAMPLE_BUFFER_SIZE))
    return(0);

  i2c_minmax(sda, n, &mn1, &mx1, &imax);
  i2c_minmax(scl, n, &mn2, &mx2, &dummy);

  if(((mx1 - mn1) < 20) || ((mx2 - mn2) < 20))
    return(0);

  //Hysteresis +-1/6 of the swing around the middle
  h1 = ((mx1 + mn1) / 2) + ((mx1 - mn1) / 6);
  l1 = ((mx1 + mn1) / 2) - ((mx1 - mn1) / 6);
  h2 = ((mx2 + mn2) / 2) + ((mx2 - mn2) / 6);
  l2 = ((mx2 + mn2) / 2) - ((mx2 - mn2) / 6);

  //v1.01a3: manual threshold: the code of the voltage, hysteresis +-1/12 of the swing (at least 2 codes)
  if(!scope_i2c_thr_auto)
  {
    int32 t1 = i2c_mv_code(csda, scope_i2c_thr_mv[scope_dec_swap ? 1 : 0]);     //v1.01b2: the thresholds stay with the channels
    int32 t2 = i2c_mv_code(cscl, scope_i2c_thr_mv[scope_dec_swap ? 0 : 1]);
    int32 y1 = ((mx1 - mn1) / 12 < 2) ? 2 : ((mx1 - mn1) / 12);
    int32 y2 = ((mx2 - mn2) / 12 < 2) ? 2 : ((mx2 - mn2) / 12);

    h1 = t1 + y1; l1 = t1 - y1;
    h2 = t2 + y2; l2 = t2 - y2;
  }

  pd = (sda[0] > ((h1 + l1) / 2));
  pc = (scl[0] > ((h2 + l2) / 2));

  for(i = 1; i < n; i++)
  {
    d = (sda[i] > h1) ? 1 : (sda[i] < l1) ? 0 : pd;
    c = (scl[i] > h2) ? 1 : (scl[i] < l2) ? 0 : pc;

    //v1.01a3: a START / STOP only with SCL really high (above its upper threshold) 2 samples before and after the SDA
    //change: SDA released right after the falling SCL of the ACK made false STOPs before
    if(pc && c && (d != pd) && i2c_scl_high(scl, n, i, h2))
    {
      //SDA changes while SCL is high: START / repeated START or STOP
      if(!d)
      {
        i2c_add(inframe ? I2C_EV_RESTART : I2C_EV_START, i, i, 0, 0, 0);
        inframe = 1;
        first   = 1;
        bits    = 0;
        byte    = 0;
      }
      else if(inframe)
      {
        i2c_add(I2C_EV_STOP, i, i, 0, 0, 0);
        inframe = 0;
      }
    }
    else if(!pc && c && inframe)
    {
      //SCL rising: a bit
      if(bits == 0)
        bstart = i;

      if(bits < 8)
      {
        byte = (uint8)((byte << 1) | d);
        bits++;
      }
      else
      {
        i2c_add(I2C_EV_BYTE, bstart, i, byte, d ? 0 : 1, first);

        //v1.01a3: 10 bit address: 11110 a9 a8 R/W, then (write) the low 8 bits as the next byte
        if(scope_i2c_addr10 && i2c_nev)
        {
          I2CEVENT *ev = &i2c_ev[i2c_nev - 1];

          if(first && ((byte & 0xF8) == 0xF0))
          {
            a10hi = (byte >> 1) & 3;
            ev->a10 = (uint16)(a10hi << 8);
            a10next = !(byte & 1);
          }
          else if(a10next)
          {
            ev->addr = 2;
            ev->a10  = (uint16)((a10hi << 8) | byte);
            a10next  = 0;
          }
        }

        first = 0;
        bits  = 0;
        byte  = 0;
      }
    }

    pd = d;
    pc = c;
  }

  //The label band: above the highest SDA sample
  i2c_band_y = scope_get_y_sample(csda, imax) - 20;     //v1.01b2: the SDA channel

  if(i2c_band_y < 50)  i2c_band_y = 50;
  if(i2c_band_y > 420) i2c_band_y = 420;

  return(1);
}

//v1.01b1: the levels of a channel for UART / SPI as I2C makes them (auto 50 % or the manual mV, hysteresis); the
//digital record into dig; 0 when the swing is below 20 codes. *imax the index of the highest sample (label band).
static uint8 dec_dig[2][MAX_SAMPLE_BUFFER_SIZE];

static uint32 dec_digital(uint32 c, uint32 n, uint32 *imax)
{
  PCHANNELSETTINGS ch = c ? &scopesettings.channel2 : &scopesettings.channel1;
  const uint8 *b = ch->tracebuffer;
  uint8 *d = dec_dig[c];
  int32 mn, mx, h, l, t, y;
  uint32 i;
  uint8 pv;

  i2c_minmax(b, n, &mn, &mx, imax);

  if((mx - mn) < 20)
    return(0);

  h = ((mx + mn) / 2) + ((mx - mn) / 6);
  l = ((mx + mn) / 2) - ((mx - mn) / 6);

  if(!scope_i2c_thr_auto)
  {
    t = i2c_mv_code(ch, scope_i2c_thr_mv[c]);
    y = ((mx - mn) / 12 < 2) ? 2 : ((mx - mn) / 12);
    h = t + y;
    l = t - y;
  }

  pv = (b[0] > ((h + l) / 2));

  for(i = 0; i < n; i++)
  {
    pv = (b[i] > h) ? 1 : (b[i] < l) ? 0 : pv;
    d[i] = pv;
  }

  return(1);
}

//v1.01b8: the baud rate measured from the record (UART: both lines when on, LIN / others: CH1, CH2 with Swap): the
//shortest pulse is about one bit; the pulses up to 12 bits long, each divided by its number of bits, give the bit time
//on average. 0 when there are too few edges.
static uint32 dec_measure_baud(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, i, last, run, m = 0xFFFFFFFF, imax, runs = 0;
  uint32 cmin, cmax;
  double total = 0.0, bits = 0.0, k;

  if((n < 16) || (n > MAX_SAMPLE_BUFFER_SIZE))
    return(0);

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  if(scope_dec_proto == DEC_UART)
  {
    cmin = 0;
    cmax = 1;
  }
  else
    cmin = cmax = scope_dec_swap ? 1 : 0;

  //The shortest pulse (2 samples at least), not the first and last ones (cut by the record)
  for(c = cmin; c <= cmax; c++)
  {
    if(!(c ? scopesettings.channel2.enable : scopesettings.channel1.enable) || !dec_digital(c, n, &imax))
      continue;

    for(i = 1, last = 0; i < n; i++)
    {
      if(dec_dig[c][i] == dec_dig[c][i - 1])
        continue;

      run = i - last;

      if(last && (run >= 2) && (run < m))
        m = run;

      if(last)
        runs++;

      last = i;
    }
  }

  if((runs < 4) || (m == 0xFFFFFFFF))
    return(0);

  for(c = cmin; c <= cmax; c++)
  {
    if(!(c ? scopesettings.channel2.enable : scopesettings.channel1.enable) || !dec_digital(c, n, &imax))
      continue;

    for(i = 1, last = 0; i < n; i++)
    {
      if(dec_dig[c][i] == dec_dig[c][i - 1])
        continue;

      run = i - last;

      if(last && (run >= 2) && (run <= (12 * m)))
      {
        k = (double)(uint32)(((double)run / (double)m) + 0.5);

        if(k < 1.0)
          k = 1.0;

        total += (double)run;
        bits  += k;
      }

      last = i;
    }
  }

  if(bits < 1.0)
    return(0);

  return((uint32)(((double)sample_rate[sr] * bits / total) + 0.5));
}

//v1.01b8: the nearest rate of a table to the measured one (by ratio); -1 when nothing was measured
static int32 dec_nearest_baud(const uint32 *tab, uint32 n)
{
  uint32 b = dec_measure_baud(), i;
  int32  best = -1;
  double d, bd = 1e9;

  if(!b)
    return(-1);

  for(i = 0; i < n; i++)
  {
    d = ((double)tab[i] > (double)b) ? ((double)tab[i] / (double)b) : ((double)b / (double)tab[i]);

    if(d < bd)
    {
      bd   = d;
      best = (int32)i;
    }
  }

  return(best);
}

static int32 dec_band(PCHANNELSETTINGS ch, uint32 imax)
{
  int32 y = scope_get_y_sample(ch, imax) - 20;

  if(y < 50)  y = 50;
  if(y > 420) y = 420;

  return(y);
}

static uint32 uart_decode(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, imax, nb = scope_uart_7bit ? 7 : 8;
  uint32 i, k, v, bit, ones, flags, idle = scope_uart_inv ? 0 : 1, any = 0;
  double spb, pos;
  int32  pi;
  PCHANNELSETTINGS ch;

  i2c_nev  = 0;
  dec_err  = 0;

  if((n < 16) || (n > MAX_SAMPLE_BUFFER_SIZE))
    return(0);

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  spb = (double)sample_rate[sr] / (double)uart_bauds[scope_uart_baud % UART_BAUDS];

  if(spb < 3.0)
  {
    dec_err = 1;
    return(0);
  }

  for(c = 0; c < 2; c++)
  {
    ch = c ? &scopesettings.channel2 : &scopesettings.channel1;

    if(!ch->enable || !dec_digital(c, n, &imax))
      continue;

    if(c) dec_band2_y = dec_band(ch, imax);
    else  i2c_band_y  = dec_band(ch, imax);

    //v1.01b2: the band of CH1 is i2c_band_y, of CH2 dec_band2_y; line = TX / RX (CH1 / CH2, swapped with Swap)

    any = 1;

    for(i = 1; i < n; i++)
    {
      //A start bit: the line leaves idle
      if(!((dec_dig[c][i - 1] == idle) && (dec_dig[c][i] != idle)))
        continue;

      pos = (double)i + (spb * 0.5);

      if(((uint32)pos >= n) || (dec_dig[c][(uint32)pos] == idle))
        continue;

      //Data bits, LSB first, at their middles
      for(k = 0, v = 0, ones = 0; k < nb; k++)
      {
        pi = (int32)((double)i + (spb * (1.5 + k)));

        if(pi >= (int32)n)
          break;

        bit = (dec_dig[c][pi] == idle) ? 1 : 0;
        v |= bit << k;
        ones += bit;
      }

      if(k < nb)
        break;

      flags = 0;
      k = 1 + nb;

      if(scope_uart_parity)
      {
        pi = (int32)((double)i + (spb * (k + 0.5)));

        if(pi >= (int32)n)
          break;

        bit = (dec_dig[c][pi] == idle) ? 1 : 0;
        ones += bit;

        //Even: the ones with the parity bit even; odd: odd
        if((ones & 1) != ((scope_uart_parity == 2) ? 1 : 0))
          flags |= 1;

        k++;
      }

      pi = (int32)((double)i + (spb * (k + 0.5)));

      if(pi >= (int32)n)
        break;

      if(dec_dig[c][pi] != idle)
        flags |= 2;

      i2c_add(DEC_EV_UART, (int32)i, (int32)((double)i + (spb * (k + (scope_uart_stop2 ? 2 : 1)))), (uint8)v, 0, 0);
      i2c_ev[i2c_nev - 1].line  = (uint8)(c ^ scope_dec_swap);     //v1.01b2
      i2c_ev[i2c_nev - 1].flags = (uint8)flags;
      i2c_ev[i2c_nev - 1].v16   = (uint16)v;

      //On after the middle of the stop bit
      i = (uint32)pi;
    }
  }

  //TX and RX in time order (insertion, the lists are short)
  for(i = 1; i < i2c_nev; i++)
  {
    I2CEVENT t = i2c_ev[i];

    for(k = i; (k > 0) && (i2c_ev[k - 1].i0 > t.i0); k--)
      i2c_ev[k] = i2c_ev[k - 1];

    i2c_ev[k] = t;
  }

  return(any);
}

static int32 spi_edges[8192];

static uint32 spi_decode(void)
{
  uint32 n = fpgasettings.totalsamples, imax, dummy, i, ne = 0, k, m, bits = 0, wbits = scope_spi_16 ? 16 : 8;
  uint32 rising = !(((scope_spi_mode >> 1) ^ scope_spi_mode) & 1), word = 0;
  int32  iv[64], gap, prev = -0x7FFFFFFF, wstart = 0, t;

  i2c_nev = 0;
  dec_err = 0;

  if(!scopesettings.channel1.enable || !scopesettings.channel2.enable || (n < 16) || (n > MAX_SAMPLE_BUFFER_SIZE))
    return(0);

  //v1.01b2: Swap: SCLK on CH2, data on CH1
  {
    uint32 ck = scope_dec_swap ? 1 : 0;

    if(!dec_digital(ck, n, &dummy) || !dec_digital(ck ^ 1, n, &imax))
      return(0);

    if(ck) i2c_band_y  = dec_band(&scopesettings.channel1, imax);
    else   dec_band2_y = dec_band(&scopesettings.channel2, imax);

    //The data edges of the clock
    for(i = 1; (i < n) && (ne < 8192); i++)
      if((dec_dig[ck][i] != dec_dig[ck][i - 1]) && (dec_dig[ck][i] == (rising ? 1 : 0)))
        spi_edges[ne++] = (int32)i;
  }

  if(ne < 2)
    return(1);

  //The typical clock period: the median of the first intervals; a frame gap is more than 4 of them
  for(m = 0; (m < 64) && ((m + 1) < ne); m++)
    iv[m] = spi_edges[m + 1] - spi_edges[m];

  for(i = 1; i < m; i++)
  {
    t = iv[i];

    for(k = i; (k > 0) && (iv[k - 1] > t); k--)
      iv[k] = iv[k - 1];

    iv[k] = t;
  }

  gap = 4 * iv[m / 2];

  if(gap < 3)
    gap = 3;

  for(i = 0; i < ne; i++)
  {
    int32 e = spi_edges[i];

    if((i == 0) || ((e - prev) > gap))
    {
      //A new frame: a word not finished is shown with its bits
      if(bits)
      {
        i2c_add(DEC_EV_SPIWORD, wstart, prev, (uint8)word, 0, 0);
        i2c_ev[i2c_nev - 1].v16   = (uint16)word;
        i2c_ev[i2c_nev - 1].flags = 1;
        i2c_ev[i2c_nev - 1].a10   = (uint16)bits;
      }

      i2c_add(DEC_EV_SPIFRAME, e, e, 0, 0, 0);
      bits = 0;
      word = 0;
    }

    if(bits == 0)
      wstart = e;

    //The data line at the edge
    if(scope_spi_lsb)
      word |= (uint32)dec_dig[scope_dec_swap ? 0 : 1][e] << bits;
    else
      word = (word << 1) | dec_dig[scope_dec_swap ? 0 : 1][e];

    if(++bits == wbits)
    {
      i2c_add(DEC_EV_SPIWORD, wstart, e, (uint8)word, 0, 0);
      i2c_ev[i2c_nev - 1].v16 = (uint16)word;
      bits = 0;
      word = 0;
    }

    prev = e;
  }

  if(bits)
  {
    i2c_add(DEC_EV_SPIWORD, wstart, prev, (uint8)word, 0, 0);
    i2c_ev[i2c_nev - 1].v16   = (uint16)word;
    i2c_ev[i2c_nev - 1].flags = 1;
    i2c_ev[i2c_nev - 1].a10   = (uint16)bits;
  }

  return(1);
}

//v1.01b2: the line of 1-Wire / LIN: CH1, CH2 with Swap; its band
static uint32 dec_line(uint32 n, uint32 *c)
{
  PCHANNELSETTINGS ch;
  uint32 imax;

  *c = scope_dec_swap ? 1 : 0;
  ch = *c ? &scopesettings.channel2 : &scopesettings.channel1;

  if(!ch->enable || (n < 16) || (n > MAX_SAMPLE_BUFFER_SIZE) || !dec_digital(*c, n, &imax))
    return(0);

  if(*c) dec_band2_y = dec_band(ch, imax);
  else   i2c_band_y  = dec_band(ch, imax);

  return(1);
}

//v1.01b2: 1-Wire: the low pulses of the line (idle high). A low of 480 us and more (overdrive 48 us) is a RESET; a low
//of 60..300 us (overdrive 6..30) starting within 80 us (8) after the reset ends is the slaves' presence (flags bit 0
//of the reset); a low shorter than 15 us (2) is a 1 bit, longer (up to 120 us, overdrive 16) a 0 bit; 8 bits LSB first
//make a byte. Read slots look the same (the slave holds the line low for a 0). At least 1 sample per 2 us (0.25 us).
static uint32 ow_decode(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, i, a, bits = 0, v = 0, bstart = 0;
  double us;
  int32  lastreset = -1, resetend = 0;
  uint32 od = scope_ow_overdrive;
  uint32 nb = 0, srch = 0, st = 0, sv = 0, sfl = 0, sid = 0, sstart = 0;     //v1.01c6: bytes after the reset, Search ROM triplets

  i2c_nev = 0;
  dec_err = 0;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  us = 1000000.0 / (double)sample_rate[sr];     //us per sample

  if(us > (od ? 0.25 : 2.0))
  {
    dec_err = 1;
    return(0);
  }

  if(!dec_line(n, &c))
    return(0);

  for(i = 1; i < n; i++)
  {
    double dur, after;

    if(!(dec_dig[c][i - 1] && !dec_dig[c][i]))
      continue;

    //A low pulse from i to a
    for(a = i; (a < n) && !dec_dig[c][a]; a++);

    if(a >= n)
      break;

    dur = (double)(a - i) * us;

    if(dur >= (od ? 48.0 : 480.0))
    {
      i2c_add(DEC_EV_OWRESET, (int32)i, (int32)a, 0, 0, 0);
      lastreset = (int32)(i2c_nev - 1);
      resetend  = (int32)a;
      bits = 0;
      v    = 0;
      nb   = 0;     //v1.01c6
      srch = 0;
    }
    else if((lastreset >= 0) && ((after = (double)((int32)i - resetend) * us) <= (od ? 8.0 : 80.0)) &&
            (dur >= (od ? 6.0 : 60.0)) && (dur <= (od ? 30.0 : 300.0)) && !(i2c_ev[lastreset].flags & 1))
    {
      //The presence pulse
      i2c_ev[lastreset].flags |= 1;
      i2c_ev[lastreset].i1 = (int32)a;
      (void)after;
    }
#if 0     //v1.01c6: + Search ROM / Alarm search, below
    else if(dur <= (od ? 16.0 : 120.0))
    {
      if(bits == 0)
        bstart = i;

      if(dur < (od ? 2.0 : 15.0))
        v |= 1 << bits;

      if(++bits == 8)
      {
        i2c_add(DEC_EV_OWBYTE, (int32)bstart, (int32)a, (uint8)v, 0, 0);
        bits = 0;
        v    = 0;
      }
    }
#endif
    else if(dur <= (od ? 16.0 : 120.0))
    {
      uint32 bit = (dur < (od ? 2.0 : 15.0)) ? 1 : 0;

      //v1.01c6: after Search ROM (F0) / Alarm search (EC) as the ROM command: 64 triplets of slots (the bit of the
      //slaves, its complement, the direction the master writes). The directions are the ROM found: 8 bytes as
      //DEC_EV_OWBYTE with flags bit 3 (search); bit 4 when a triplet read 1 and 1 (no slave answered).
      if(srch)
      {
        uint32 k = st % 3, bn = st / 3;

        if(k == 0)
        {
          if((bn % 8) == 0)
            sstart = i;

          sid = bit;
        }
        else if(k == 1)
        {
          if(sid && bit)
            sfl |= 0x10;
        }
        else
        {
          sv |= bit << (bn % 8);

          if((bn % 8) == 7)
          {
            i2c_add(DEC_EV_OWBYTE, (int32)sstart, (int32)a, (uint8)sv, 0, 0);

            if(i2c_nev && (i2c_ev[i2c_nev - 1].i0 == (int32)sstart))
              i2c_ev[i2c_nev - 1].flags |= 0x08 | sfl;

            sv  = 0;
            sfl = 0;
          }
        }

        if(++st >= 192)
          srch = 0;
      }
      else
      {
        if(bits == 0)
          bstart = i;

        if(bit)
          v |= 1 << bits;

        if(++bits == 8)
        {
          i2c_add(DEC_EV_OWBYTE, (int32)bstart, (int32)a, (uint8)v, 0, 0);

          //The ROM command after a reset: Search ROM / Alarm search start the triplets
          if((nb == 0) && ((v == 0xF0) || (v == 0xEC)))
          {
            srch = 1;
            st   = 0;
            sv   = 0;
            sfl  = 0;
          }

          nb++;
          bits = 0;
          v    = 0;
        }
      }
    }

    i = a;
  }

  return(1);
}

//v1.01b4: the checksum type the LIN version wants for a PID: 1 classic, 2 enhanced (LIN 2.x: classic for the
//diagnostic frames 3C / 3D), 0 Auto (either)
static uint32 lin_sum_want(uint32 pid)
{
  if(scope_lin_ver == 1)
    return(1);

  if(scope_lin_ver == 2)
    return((((pid & 0x3F) == 0x3C) || ((pid & 0x3F) == 0x3D)) ? 1 : 2);

  return(0);
}

static uint32 lin_sum_ok(uint32 got, uint32 pid)
{
  uint32 w = lin_sum_want(pid);

  return(w ? (got == w) : (got != 0));
}

//v1.01b2: LIN: a BREAK is the line low for 11 bit times and more; then the bytes as UART 8N1 at the LIN baud rate:
//SYNC (0x55), PID (6 bit ID + 2 parity bits), data, and the last byte before the next BREAK (or the end) is the
//checksum (classic: the data, enhanced: PID + data, sum with carry, inverted). addr = 0 SYNC, 1 PID, 2 data,
//3 checksum; flags bit 1 framing, 2 SYNC not 0x55, 3 PID parity, 4 checksum; a10 of the checksum 1 classic, 2 enhanced.
static uint32 lin_decode(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, i, a, k, v, bit, role = 2, fstart = 0, e;
  double sb;
  int32  pi;

  i2c_nev = 0;
  dec_err = 0;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  sb = (double)sample_rate[sr] / (double)lin_bauds[scope_lin_baud % LIN_BAUDS];

  if(sb < 3.0)
  {
    dec_err = 1;
    return(0);
  }

  if(!dec_line(n, &c))
    return(0);

  for(i = 1; i < n; i++)
  {
    if(!(dec_dig[c][i - 1] && !dec_dig[c][i]))
      continue;

    for(a = i; (a < n) && !dec_dig[c][a]; a++);

    //BREAK
    if((double)(a - i) >= (11.0 * sb))
    {
      i2c_add(DEC_EV_LINBREAK, (int32)i, (int32)a, 0, 0, 0);
      role = 0;
      i = a;
      continue;
    }

    //A byte 8N1 from the start bit at i
    for(k = 0, v = 0; k < 8; k++)
    {
      pi = (int32)((double)i + (sb * (1.5 + k)));

      if(pi >= (int32)n)
        break;

      bit = dec_dig[c][pi];
      v |= bit << k;
    }

    if(k < 8)
      break;

    pi = (int32)((double)i + (sb * 9.5));

    if(pi >= (int32)n)
      break;

    i2c_add(DEC_EV_LINBYTE, (int32)i, (int32)((double)i + (sb * 10.0)), (uint8)v, 0, (uint8)((role > 2) ? 2 : role));
    i2c_ev[i2c_nev - 1].flags = dec_dig[c][pi] ? 0 : 2;

    if(role == 0)
    {
      if(v != 0x55)
        i2c_ev[i2c_nev - 1].flags |= 4;
    }
    else if(role == 1)
    {
      //PID parity: P0 = ID0 ^ ID1 ^ ID2 ^ ID4, P1 = !(ID1 ^ ID3 ^ ID4 ^ ID5)
      uint32 id = v & 0x3F, p0, p1;

      p0 = ((id >> 0) ^ (id >> 1) ^ (id >> 2) ^ (id >> 4)) & 1;
      p1 = (~((id >> 1) ^ (id >> 3) ^ (id >> 4) ^ (id >> 5))) & 1;

      if((v >> 6) != (p0 | (p1 << 1)))
        i2c_ev[i2c_nev - 1].flags |= 8;
    }

    role++;
    i = (uint32)pi;
  }

  //The checksums: the last byte of every frame (after SYNC, PID and at least one data byte)
  for(e = 0; e <= i2c_nev; e++)
  {
    if((e == i2c_nev) || (i2c_ev[e].type == DEC_EV_LINBREAK))
    {
      //The frame from fstart to e - 1: SYNC, PID, data ..., checksum
      if((e >= (fstart + 4)) && (i2c_ev[fstart].type == DEC_EV_LINBYTE) && (i2c_ev[fstart].addr == 0))
      {
        uint32 sum = 0, f, pid = i2c_ev[fstart + 1].value, ck = i2c_ev[e - 1].value, cls, enh;

        for(f = fstart + 2; f < (e - 1); f++)
        {
          sum += i2c_ev[f].value;
          if(sum > 255) sum -= 255;
        }

        cls = (~sum) & 0xFF;
        sum += pid;
        if(sum > 255) sum -= 255;
        enh = (~sum) & 0xFF;

        i2c_ev[e - 1].addr = 3;
        i2c_ev[e - 1].a10  = (ck == enh) ? 2 : (ck == cls) ? 1 : 0;
        //v1.01b4: both right sums kept for the List (low byte classic, high byte enhanced), checked by the LIN version
        i2c_ev[e - 1].chk  = (uint16)(cls | (enh << 8));

        //if(!i2c_ev[e - 1].a10)
        if(!lin_sum_ok(i2c_ev[e - 1].a10, pid))
          i2c_ev[e - 1].flags |= 16;
      }

      fstart = e + 1;
    }
  }

  return(1);
}

#if 0     //v1.01c9: + CAN FD (the decoder below)
//v1.01c8: CAN (classic CAN 2.0A / 2.0B; CAN FD is not decoded). The line on CH1 (CH2 with Swap): RX / TX of a
//transceiver (dominant = low) or, with Inv, CAN_H single ended (dominant = high). A frame starts with a dominant edge
//after at least 7 recessive bits (idle or the end of the frame before); the bits are taken at 60 % of the bit time and
//the bit time follows every edge (resynchronisation). Bit stuffing (a bit of the other level after 5 equal bits, from
//SOF to the end of the CRC) is taken away and checked. Fields: ID (11 bit, or 29 bit with IDE), RTR, DLC (more than 8
//means 8 bytes), the data, CRC15 (x^15 + x^14 + x^10 + x^8 + x^7 + x^4 + x^3 + 1 = 0x4599) checked, CRC delimiter,
//ACK slot, ACK delimiter, 7 bit EOF. After an error the decoder waits for the next idle line.
typedef struct
{
  uint32 c, n, inv, err, same, last, crc;
  double pos, spb;
  int32  b0, b1;          //the last raw bit: start, end (sample index)
  int32  d0;              //the start of the last bit without the stuff bit
} CANRD;

static uint32 can_rec(const CANRD *r, uint32 i)
{
  return((dec_dig[r->c][i] ^ r->inv) & 1);     //1 recessive, 0 dominant
}

//One raw bit (stuff bits too): 0 / 1, -1 at the end of the record
static int32 can_raw(CANRD *r)
{
  uint32 s, k, kend, b;

  if((r->pos + r->spb) >= (double)r->n)
    return(-1);

  s = (uint32)(r->pos + (0.6 * r->spb));
  b = can_rec(r, s);

  r->b0 = (int32)r->pos;

  //The next bit starts at the next edge near one bit time, else one bit time later
  k    = (uint32)(r->pos + (0.5 * r->spb));
  kend = (uint32)(r->pos + (1.5 * r->spb));

  if(kend > r->n)
    kend = r->n;

  for(; k < kend; k++)
    if(can_rec(r, k) != can_rec(r, k - 1))
      break;

  r->pos = (k < kend) ? (double)k : (r->pos + r->spb);
  r->b1  = (int32)r->pos;
  return((int32)b);
}

//One bit without stuffing (and into the CRC when crc is set): 0 / 1, -1 at the end, -2 a stuff error
static int32 can_bit(CANRD *r, uint32 crc)
{
  int32 b;

  if(r->same == 5)
  {
    b = can_raw(r);

    if(b < 0)
      return(-1);

    if((uint32)b == r->last)
    {
      r->err = CAN_FL_STUFF;
      return(-2);
    }

    r->last = (uint32)b;
    r->same = 1;
  }

  b = can_raw(r);

  if(b < 0)
    return(-1);

  r->d0 = r->b0;

  if((uint32)b == r->last)
    r->same++;
  else
  {
    r->last = (uint32)b;
    r->same = 1;
  }

  if(crc)
  {
    uint32 nxt = (uint32)b ^ ((r->crc >> 14) & 1);

    r->crc = (r->crc << 1) & 0x7FFF;

    if(nxt)
      r->crc ^= 0x4599;
  }

  return(b);
}

//n bits MSB first into *v; 0 when the frame broke off (end of the record or a stuff error)
static uint32 can_bits(CANRD *r, uint32 n, uint32 crc, uint32 *v, int32 *start)
{
  int32 b;

  *v = 0;

  for(; n; n--)
  {
    b = can_bit(r, crc);

    if(b < 0)
      return(0);

    if(start && (*start < 0))
      *start = r->d0;

    *v = (*v << 1) | (uint32)b;
  }

  return(1);
}

static void can_add(uint32 role, int32 i0, int32 i1, uint32 value, uint32 flags)
{
  i2c_add(DEC_EV_CANFIELD, i0, i1, (uint8)value, 0, (uint8)role);

  if(i2c_nev && (i2c_ev[i2c_nev - 1].i0 == i0) && (i2c_ev[i2c_nev - 1].type == DEC_EV_CANFIELD))
  {
    i2c_ev[i2c_nev - 1].flags = (uint8)flags;
    i2c_ev[i2c_nev - 1].v16   = (uint16)value;
  }
}

//The error event where the frame broke off
static void can_add_err(CANRD *r)
{
  can_add(CAN_F_ERR, r->b0, (r->b1 > r->b0) ? r->b1 : (r->b0 + 1), 0, r->err ? r->err : CAN_FL_FORM);
}

static uint32 can_decode(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, i, run, id, idh, ide, rtr, dlc, nd, k, v, crc;
  int32  s0, e0;
  CANRD  r;

  i2c_nev = 0;
  dec_err = 0;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  r.spb = (double)sample_rate[sr] / (double)can_bauds[scope_can_baud % CAN_BAUDS];

  if(r.spb < 3.0)
  {
    dec_err = 1;
    return(0);
  }

  if(!dec_line(n, &c))
    return(0);

  r.c   = c;
  r.n   = n;
  r.inv = scope_can_inv ? 1 : 0;

  for(i = 1, run = 0; i < n; i++)
  {
    //The recessive run before a dominant edge: at least 7 bits (the end of a frame or the idle bus)
    if(can_rec(&r, i - 1))
      run++;
    else
      run = 0;

    if(!(can_rec(&r, i - 1) && !can_rec(&r, i)) || ((double)run < (7.0 * r.spb)))
      continue;

    //SOF
    r.pos  = (double)i;
    r.err  = 0;
    r.same = 0;
    r.last = 2;
    r.crc  = 0;

    {
      int32 b = can_bit(&r, 1);

      if(b < 0)
        break;

      //A short dominant spike, no SOF
      if(b != 0)
        continue;
    }

    i2c_add(DEC_EV_CANSOF, r.b0, r.b1, 0, 0, 0);

    //Arbitration: 11 bit ID, RTR / SRR, IDE
    s0 = -1;

    if(!can_bits(&r, 11, 1, &id, &s0) || !can_bits(&r, 1, 1, &rtr, 0) || !can_bits(&r, 1, 1, &ide, 0))
      goto broke;

    idh = 0;

    if(ide)
    {
      //Extended: 18 more ID bits, RTR, r1
      if(!can_bits(&r, 18, 1, &v, 0) || !can_bits(&r, 1, 1, &rtr, 0))
        goto broke;

      id = (id << 18) | v;
    }

    e0 = r.b1;
    can_add(CAN_F_ID, s0, e0, id & 0xFFFF, (ide ? CAN_FL_EXT : 0) | (rtr ? CAN_FL_RTR : 0));
    idh = id >> 16;

    if(i2c_nev && (i2c_ev[i2c_nev - 1].type == DEC_EV_CANFIELD))
      i2c_ev[i2c_nev - 1].a10 = (uint16)idh;

    //r1 (extended) and r0, then the DLC
    if(!can_bits(&r, ide ? 2 : 1, 1, &v, 0))
      goto broke;

    s0 = -1;

    if(!can_bits(&r, 4, 1, &dlc, &s0))
      goto broke;

    can_add(CAN_F_DLC, s0, r.b1, dlc, 0);

    //The data bytes (none for a remote frame)
    nd = rtr ? 0 : ((dlc > 8) ? 8 : dlc);

    for(k = 0; k < nd; k++)
    {
      s0 = -1;

      if(!can_bits(&r, 8, 1, &v, &s0))
        goto broke;

      can_add(CAN_F_DATA, s0, r.b1, v, 0);
    }

    //CRC (the CRC of everything before it is ready now)
    crc = r.crc;
    s0  = -1;

    if(!can_bits(&r, 15, 0, &v, &s0))
      goto broke;

    //A stuff bit after the CRC when its last 5 bits were equal
    if(r.same == 5)
    {
      int32 b = can_raw(&r);

      if(b < 0)
        break;

      if((uint32)b == r.last)
      {
        r.err = CAN_FL_STUFF;
        goto broke;
      }
    }

    can_add(CAN_F_CRC, s0, r.b1, v, (v != crc) ? CAN_FL_CRC : 0);

    if(i2c_nev && (i2c_ev[i2c_nev - 1].type == DEC_EV_CANFIELD))
      i2c_ev[i2c_nev - 1].chk = (uint16)crc;

    //CRC delimiter, ACK slot, ACK delimiter, EOF (no stuffing)
    {
      int32  cd, ack, ad, b;
      uint32 fl = 0, a0, a1;

      cd  = can_raw(&r);
      ack = can_raw(&r);
      a0  = (uint32)r.b0;
      a1  = (uint32)r.b1;
      ad  = can_raw(&r);

      if((cd < 0) || (ack < 0) || (ad < 0))
        break;

      if(!cd || !ad)
        fl |= CAN_FL_FORM;

      if(ack)
        fl |= CAN_FL_NOACK;

      for(k = 0; k < 7; k++)
      {
        b = can_raw(&r);

        if(b < 0)
          break;

        if(!b)
          fl |= CAN_FL_FORM;
      }

      can_add(CAN_F_ACK, (int32)a0, (int32)a1, ack ? 0 : 1, fl);
    }

    //After the EOF the line is idle: a frame may follow after the 3 bit intermission
    i   = (uint32)r.pos;
    run = (uint32)(10.0 * r.spb);
    continue;

broke:
    //The record ended in the frame: no error; else the error where it broke off
    if((r.pos + r.spb) < (double)n)
      can_add_err(&r);

    i   = (uint32)r.pos;
    run = 0;
  }

  return(1);
}

#endif

//v1.01c9: CAN and CAN FD (ISO 11898-1:2015). As v1.01c8 for classic frames; an FD frame is found by its FDF bit (r0 of a
//standard, r1 of an extended frame recessive), always (no setting). FD: RRS, FDF, res, BRS, ESI, the DLC (9..15 = 12, 16,
//20, 24, 32, 48, 64 bytes), with BRS the bits from the sample point of BRS to the sample point of the CRC delimiter at
//the data bit rate; after the data the stuff count (3 bit Gray code of the dynamic stuff bits mod 8 and an even parity
//bit) and the CRC (17 bit up to 16 bytes, 21 bit above) with a fixed stuff bit before every 4 bits (the first before the
//stuff count). The CRC of an FD frame takes SOF .. data with the dynamic stuff bits and the stuff count, starting with
//the top bit set (ISO); the non-ISO CAN FD of Bosch (without the stuff count) is not decoded.
typedef struct
{
  uint32 c, n, inv, err, same, last, crc, nstuff, crc17, crc21;
  double pos, spb;
  int32  b0, b1;          //the last raw bit: start, end (sample index)
  int32  d0;              //the start of the last bit without the stuff bit
} CANRD;

static uint32 can_crc_step(uint32 reg, uint32 bit, uint32 nbits, uint32 poly)
{
  uint32 nxt = (bit ^ (reg >> (nbits - 1))) & 1;

  reg = (reg << 1) & ((1u << nbits) - 1);

  if(nxt)
    reg ^= poly;

  return(reg);
}

static uint32 can_rec(const CANRD *r, uint32 i)
{
  return((dec_dig[r->c][i] ^ r->inv) & 1);     //1 recessive, 0 dominant
}

//One raw bit (stuff bits too): 0 / 1, -1 at the end of the record
static int32 can_raw(CANRD *r)
{
  uint32 s, k, kend, b;

  if((r->pos + r->spb) >= (double)r->n)
    return(-1);

  s = (uint32)(r->pos + (0.6 * r->spb));
  b = can_rec(r, s);

  r->b0 = (int32)r->pos;

  //The next bit starts at the next edge near one bit time, else one bit time later
  k    = (uint32)(r->pos + (0.5 * r->spb));
  kend = (uint32)(r->pos + (1.5 * r->spb));

  if(k < 1)
    k = 1;

  if(kend > r->n)
    kend = r->n;

  for(; k < kend; k++)
    if(can_rec(r, k) != can_rec(r, k - 1))
      break;

  r->pos = (k < kend) ? (double)k : (r->pos + r->spb);
  r->b1  = (int32)r->pos;
  return((int32)b);
}

//The CRCs of a bit: classic CRC15 without stuff bits, the FD CRCs with them (stuff = 1: a dynamic stuff bit)
static void can_crc_bit(CANRD *r, uint32 b, uint32 stuff)
{
  if(!stuff)
    r->crc = can_crc_step(r->crc, b, 15, 0x4599);

  r->crc17 = can_crc_step(r->crc17, b, 17, 0x1685B);
  r->crc21 = can_crc_step(r->crc21, b, 21, 0x102899);
}

//One bit without stuffing (and into the CRCs when crc is set): 0 / 1, -1 at the end, -2 a stuff error
static int32 can_bit(CANRD *r, uint32 crc)
{
  int32 b;

  if(r->same == 5)
  {
    b = can_raw(r);

    if(b < 0)
      return(-1);

    if((uint32)b == r->last)
    {
      r->err = CAN_FL_STUFF;
      return(-2);
    }

    r->last = (uint32)b;
    r->same = 1;
    r->nstuff++;

    if(crc)
      can_crc_bit(r, (uint32)b, 1);
  }

  b = can_raw(r);

  if(b < 0)
    return(-1);

  r->d0 = r->b0;

  if((uint32)b == r->last)
    r->same++;
  else
  {
    r->last = (uint32)b;
    r->same = 1;
  }

  if(crc)
    can_crc_bit(r, (uint32)b, 0);

  return(b);
}

//n bits MSB first into *v; 0 when the frame broke off (end of the record or a stuff error)
static uint32 can_bits(CANRD *r, uint32 n, uint32 crc, uint32 *v, int32 *start)
{
  int32 b;

  *v = 0;

  for(; n; n--)
  {
    b = can_bit(r, crc);

    if(b < 0)
      return(0);

    if(start && (*start < 0))
      *start = r->d0;

    *v = (*v << 1) | (uint32)b;
  }

  return(1);
}

//FD: one bit of the stuff count / CRC field with a fixed stuff bit before every 4th one (j counts from 0); -1 at the
//end, -2 a wrong fixed stuff bit
static int32 can_fd_crcbit(CANRD *r, uint32 j)
{
  int32 b;

  if((j % 4) == 0)
  {
    b = can_raw(r);

    if(b < 0)
      return(-1);

    if((uint32)b == r->last)
    {
      r->err = CAN_FL_STUFF;
      return(-2);
    }

    r->last = (uint32)b;
  }

  b = can_raw(r);

  if(b >= 0)
    r->last = (uint32)b;

  return(b);
}

static void can_add(uint32 role, int32 i0, int32 i1, uint32 value, uint32 flags)
{
  i2c_add(DEC_EV_CANFIELD, i0, i1, (uint8)value, 0, (uint8)role);

  if(i2c_nev && (i2c_ev[i2c_nev - 1].i0 == i0) && (i2c_ev[i2c_nev - 1].type == DEC_EV_CANFIELD))
  {
    i2c_ev[i2c_nev - 1].flags = (uint8)flags;
    i2c_ev[i2c_nev - 1].v16   = (uint16)value;
  }
}

//The last event when it is the field just added
static I2CEVENT *can_last(int32 i0)
{
  if(i2c_nev && (i2c_ev[i2c_nev - 1].type == DEC_EV_CANFIELD) && (i2c_ev[i2c_nev - 1].i0 == i0))
    return(&i2c_ev[i2c_nev - 1]);

  return(0);
}

//The error event where the frame broke off (value 2: too few samples per bit in the FD data phase)
static void can_add_err(CANRD *r, uint32 value)
{
  can_add(CAN_F_ERR, r->b0, (r->b1 > r->b0) ? r->b1 : (r->b0 + 1), value, r->err ? r->err : CAN_FL_FORM);
}

//The 3 bit Gray code of the stuff count with its even parity bit (4 bits, the parity last)
static uint32 can_fd_sc(uint32 nstuff)
{
  static const uint8 gray[8] = { 0, 1, 3, 2, 6, 7, 5, 4 };
  uint32 g = gray[nstuff & 7], p = ((g >> 2) ^ (g >> 1) ^ g) & 1;

  return((g << 1) | p);
}

static uint32 can_decode(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, i, run, id, ide, rtr, dlc, nd, k, v, crc, x;
  uint32 fdf, brs, esi, fd;
  int32  s0, e0, b;
  double spbn, spbd;
  CANRD  r;

  i2c_nev = 0;
  dec_err = 0;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  spbn = (double)sample_rate[sr] / (double)can_bauds[scope_can_baud % CAN_BAUDS];
  spbd = (double)sample_rate[sr] / (double)can_dbauds[scope_can_dbaud % CAN_DBAUDS];

  if(spbn < 3.0)
  {
    dec_err = 1;
    return(0);
  }

  if(!dec_line(n, &c))
    return(0);

  r.c   = c;
  r.n   = n;
  r.inv = scope_can_inv ? 1 : 0;

  for(i = 1, run = 0; i < n; i++)
  {
    //The recessive run before a dominant edge: at least 7 bits (the end of a frame or the idle bus)
    if(can_rec(&r, i - 1))
      run++;
    else
      run = 0;

    if(!(can_rec(&r, i - 1) && !can_rec(&r, i)) || ((double)run < (7.0 * spbn)))
      continue;

    //SOF
    r.pos    = (double)i;
    r.spb    = spbn;
    r.err    = 0;
    r.same   = 0;
    r.last   = 2;
    r.crc    = 0;
    r.nstuff = 0;
    r.crc17  = 1u << 16;     //ISO CAN FD: the top bit set at the start
    r.crc21  = 1u << 20;

    b = can_bit(&r, 1);

    if(b < 0)
      break;

    //A short dominant spike, no SOF
    if(b != 0)
      continue;

    i2c_add(DEC_EV_CANSOF, r.b0, r.b1, 0, 0, 0);

    crc = 0;
    v   = 0;

    //Arbitration: 11 bit ID, RTR / SRR / RRS, IDE
    s0 = -1;

    if(!can_bits(&r, 11, 1, &id, &s0) || !can_bits(&r, 1, 1, &rtr, 0) || !can_bits(&r, 1, 1, &ide, 0))
      goto broke;

    if(ide)
    {
      //Extended: 18 more ID bits, RTR (RRS in FD)
      if(!can_bits(&r, 18, 1, &v, 0) || !can_bits(&r, 1, 1, &rtr, 0))
        goto broke;

      id = (id << 18) | v;
    }

    e0 = r.b1;

    //FDF (r0 of a standard, r1 of an extended classic frame)
    if(!can_bits(&r, 1, 1, &fdf, 0))
      goto broke;

    fd = fdf;
    brs = 0;
    esi = 0;

    can_add(CAN_F_ID, s0, e0, id & 0xFFFF, (ide ? CAN_FL_EXT : 0) | ((rtr && !fd) ? CAN_FL_RTR : 0));

    if(can_last(s0))
      can_last(s0)->a10 = (uint16)(id >> 16);

    if(fd)
    {
      //res, BRS, ESI
      if(!can_bits(&r, 1, 1, &v, 0) || !can_bits(&r, 1, 1, &brs, 0))
        goto broke;

      if(brs)
      {
        //The data bit rate from the sample point of BRS: ESI starts at the next edge, else at about 80 % of BRS
        if(spbd < 3.0)
        {
          r.err = CAN_FL_FORM;
          can_add_err(&r, 2);
          i   = (uint32)r.pos;
          run = 0;
          continue;
        }

        //ESI is normally dominant after the recessive BRS: its start is the first edge after the sample point of BRS
        //(an error passive node sends ESI recessive: then about 80 % of the BRS bit is taken)
        {
          uint32 s = (uint32)((double)r.b0 + (0.6 * spbn)), kend = (uint32)((double)r.b0 + (1.2 * spbn));

          if(kend > n)
            kend = n;

          for(k = s + 1; k < kend; k++)
            if(can_rec(&r, k) != can_rec(&r, k - 1))
              break;

          r.pos = (k < kend) ? (double)k : ((double)r.b0 + (0.8 * spbn));
        }

        r.spb = spbd;
      }

      if(!can_bits(&r, 1, 1, &esi, 0))
        goto broke;
    }
    else if(ide)
    {
      //r0 of an extended classic frame
      if(!can_bits(&r, 1, 1, &v, 0))
        goto broke;
    }

    s0 = -1;

    if(!can_bits(&r, 4, 1, &dlc, &s0))
      goto broke;

    can_add(CAN_F_DLC, s0, r.b1, dlc, 0);

    if(can_last(s0))
      can_last(s0)->a10 = (uint16)((fd ? CAN_FD_FDF : 0) | (brs ? CAN_FD_BRS : 0) | (esi ? CAN_FD_ESI : 0));

    //The data bytes (none for a classic remote frame)
    nd = fd ? can_fd_len[dlc & 15] : rtr ? 0 : ((dlc > 8) ? 8 : dlc);

    for(k = 0; k < nd; k++)
    {
      s0 = -1;

      if(!can_bits(&r, 8, 1, &v, &s0))
        goto broke;

      can_add(CAN_F_DATA, s0, r.b1, v, 0);
    }

    if(!fd)
    {
      //Classic: CRC15 (the CRC of everything before it is ready now)
      crc = r.crc;
      s0  = -1;

      if(!can_bits(&r, 15, 0, &v, &s0))
        goto broke;

      //A stuff bit after the CRC when its last 5 bits were equal
      if(r.same == 5)
      {
        b = can_raw(&r);

        if(b < 0)
          break;

        if((uint32)b == r.last)
        {
          r.err = CAN_FL_STUFF;
          goto broke;
        }
      }

      can_add(CAN_F_CRC, s0, r.b1, v, (v != crc) ? CAN_FL_CRC : 0);

      if(can_last(s0))
      {
        can_last(s0)->chk = (uint16)crc;
        can_last(s0)->a10 = 15;
      }
    }
    else
    {
      //FD: the stuff count (into the CRC) and the CRC, with the fixed stuff bits
      uint32 len = (nd > 16) ? 21 : 17, sc = 0, scw = can_fd_sc(r.nstuff), j;
      I2CEVENT *ev;

      s0 = -1;

      for(j = 0; j < (4 + len); j++)
      {
        b = can_fd_crcbit(&r, j);

        if(b == -1)
          break;

        if(b < 0)
          goto broke;

        if(j < 4)
        {
          sc = (sc << 1) | (uint32)b;

          if(j == 3)
          {
            crc = (len == 17) ? r.crc17 : r.crc21;

            //The stuff count goes into the CRC too
            for(x = 0; x < 4; x++)
            {
              r.crc17 = can_crc_step(r.crc17, (sc >> (3 - x)) & 1, 17, 0x1685B);
              r.crc21 = can_crc_step(r.crc21, (sc >> (3 - x)) & 1, 21, 0x102899);
            }

            crc = (len == 17) ? r.crc17 : r.crc21;
          }
        }
        else
        {
          if(s0 < 0)
            s0 = r.b0;

          v = (j == 4) ? (uint32)b : ((v << 1) | (uint32)b);
        }
      }

      if(j < (4 + len))
        break;

      can_add(CAN_F_CRC, s0, r.b1, v & 0xFFFF, ((v != crc) ? CAN_FL_CRC : 0) | ((sc != scw) ? CAN_FL_FORM : 0));

      if((ev = can_last(s0)) != 0)
      {
        ev->value = (uint8)((sc != scw) ? 1 : 0);
        ev->line  = (uint8)(v >> 16);
        ev->chk   = (uint16)crc;
        ev->ack   = (uint8)(crc >> 16);
        ev->a10   = (uint16)len;
      }
    }

    //CRC delimiter (back to the nominal rate at its sample point), ACK slot, ACK delimiter, EOF (no stuffing)
    {
      int32  cd, ack, ad;
      uint32 fl = 0, a0, a1;

      cd = can_raw(&r);

      if(cd < 0)
        break;

      if(r.spb != spbn)
      {
        //The ACK slot starts at the next edge after the sample point of the delimiter, else 30 % of a bit later
        uint32 s = (uint32)((double)r.b0 + (0.6 * r.spb)), kend = (uint32)((double)s + (1.5 * spbn));

        if(kend > n)
          kend = n;

        for(k = s + 1; k < kend; k++)
          if(can_rec(&r, k) != can_rec(&r, k - 1))
            break;

        r.pos = (k < kend) ? (double)k : ((double)s + (0.3 * spbn));
        r.spb = spbn;
      }

      ack = can_raw(&r);
      a0  = (uint32)r.b0;
      a1  = (uint32)r.b1;
      ad  = can_raw(&r);

      if((ack < 0) || (ad < 0))
        break;

      if(!cd || !ad)
        fl |= CAN_FL_FORM;

      if(ack)
        fl |= CAN_FL_NOACK;

      for(k = 0; k < 7; k++)
      {
        b = can_raw(&r);

        if(b < 0)
          break;

        if(!b)
          fl |= CAN_FL_FORM;
      }

      can_add(CAN_F_ACK, (int32)a0, (int32)a1, ack ? 0 : 1, fl);
    }

    //After the EOF the line is idle: a frame may follow after the 3 bit intermission
    i   = (uint32)r.pos;
    run = (uint32)(10.0 * spbn);
    continue;

broke:
    //The record ended in the frame: no error; else the error where it broke off
    if((r.pos + r.spb) < (double)n)
      can_add_err(&r, 0);

    i   = (uint32)r.pos;
    run = 0;
  }

  return(1);
}

//v1.01c9: DMX512 (USITT DMX512-A): the line on CH1 (CH2 with Swap), as the RS-485 receiver gives it (idle high) or
//inverted (Inv). 250 kbit/s, 8N2, LSB first. A low of 22 bits (88 us) and more is the BREAK (10 .. 22 bits: a short
//BREAK, flags bit 2), the high after it the MAB (at least 2 bits = 8 us, else flags bit 3); then the slots: slot 0 the
//start code (00 dimmer data, CC RDM), slots 1 .. 512 the channels; a stop bit low is a framing error (bit 1), a slot
//after 512 is flagged (bit 4). Slots before the first BREAK of the record are not decoded (their numbers are unknown).
#define DMX_BAUD        250000

static uint32 dmx_rec(uint32 c, uint32 i)
{
  return((dec_dig[c][i] ^ (scope_dmx_inv ? 1 : 0)) & 1);     //1 mark (idle), 0 space
}

static uint32 dmx_decode(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, i, a, k, v, slot = 0, inpkt = 0, fl;
  double spb, bits;
  int32  pi;

  i2c_nev = 0;
  dec_err = 0;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  spb = (double)sample_rate[sr] / (double)DMX_BAUD;

  if(spb < 3.0)
  {
    dec_err = 1;
    return(0);
  }

  if(!dec_line(n, &c))
    return(0);

  for(i = 1; i < n; i++)
  {
    if(!(dmx_rec(c, i - 1) && !dmx_rec(c, i)))
      continue;

    //The low from i to a
    for(a = i; (a < n) && !dmx_rec(c, a); a++);

    if(a >= n)
      break;

    bits = (double)(a - i) / spb;

    //BREAK (a low longer than any slot: 10 bits and more) and the MAB after it
    if(bits >= 10.0)
    {
      uint32 m;

      for(m = a; (m < n) && dmx_rec(c, m); m++);

      fl = (bits < 22.0) ? DMX_FL_BREAK : 0;

      if((m < n) && ((double)(m - a) < (2.0 * spb)))
        fl |= DMX_FL_MAB;

      i2c_add(DEC_EV_DMXBREAK, (int32)i, (int32)a, 0, 0, 0);

      if(i2c_nev && (i2c_ev[i2c_nev - 1].type == DEC_EV_DMXBREAK) && (i2c_ev[i2c_nev - 1].i0 == (int32)i))
      {
        i2c_ev[i2c_nev - 1].flags = (uint8)fl;
        i2c_ev[i2c_nev - 1].v16   = (uint16)(((a - i) > 0xFFFF) ? 0xFFFF : (a - i));     //BREAK in samples
        i2c_ev[i2c_nev - 1].chk   = (uint16)(((m - a) > 0xFFFF) ? 0xFFFF : (m - a));     //MAB in samples
      }

      inpkt = 1;
      slot  = 0;
      i     = a;
      continue;
    }

    if(!inpkt)
      continue;

    //A slot 8N2 from the start bit at i
    for(k = 0, v = 0; k < 8; k++)
    {
      pi = (int32)((double)i + (spb * (1.5 + k)));

      if(pi >= (int32)n)
        break;

      v |= dmx_rec(c, (uint32)pi) << k;
    }

    pi = (int32)((double)i + (spb * 10.5));

    if((k < 8) || (pi >= (int32)n))
      break;

    fl = (!dmx_rec(c, (uint32)((double)i + (spb * 9.5))) || !dmx_rec(c, (uint32)pi)) ? DMX_FL_FRAME : 0;

    if(slot > 512)
      fl |= DMX_FL_LONG;

    i2c_add(DEC_EV_DMXSLOT, (int32)i, (int32)((double)i + (spb * 11.0)), (uint8)v, 0, 0);

    if(i2c_nev && (i2c_ev[i2c_nev - 1].type == DEC_EV_DMXSLOT) && (i2c_ev[i2c_nev - 1].i0 == (int32)i))     //added (not full)
    {
      i2c_ev[i2c_nev - 1].flags = (uint8)fl;
      i2c_ev[i2c_nev - 1].v16   = (uint16)slot;
    }

    slot++;
    i = (uint32)((double)i + (spb * 10.0));
  }

  return(1);
}

//v1.01d2: WS2812 (NeoPixel) and the LEDs with the same one wire protocol (WS2811, SK6812): the data line (DIN of the
//first LED) on CH1, CH2 with Swap, idle low. Every bit is a high and a low: a short high is a 0, a long one a 1
//(WS2812 0.4 / 0.8 us, SK6812 0.3 / 0.6, WS2811 slow 0.5 / 1.2): the limit is the middle between the shortest and
//the longest high of the record; when all highs are alike (all 0 or all 1), a high longer than 0.4 of the bit (to the
//next rising edge) is a 1. So 800 and 400 kbit/s both work without a setting. 24 bits per LED (GRB or RGB) or 32 (GRBW), MSB first. A low of 9 us and more ends the
//frame (the RESET that latches the colours; WS2812 asks 50 us, newer LEDs 280 us: shorter is flagged, not an error),
//the next bit is LED 1 again. Bits before the first RESET of the record are skipped (the LED numbers are unknown),
//unless the record starts with the line low for 9 us and more. At least 8 samples per us (10 MSa/s).
#define WS_RESET_US     9.0
#define WS_RESET_OK_US  50.0
#define WS_MIN_SPUS     8.0

static uint32 ws_decode(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, i, a, r, bit, bits = 0, v = 0, led = 0, start = 0;
  uint32 per = 0, period, high, low, inframe = 0, nb = (scope_ws_order == 2) ? 32 : 24, lim;
  double spus, rlen;

  i2c_nev = 0;
  dec_err = 0;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  spus = (double)sample_rate[sr] / 1000000.0;     //samples per us

  if(spus < WS_MIN_SPUS)
  {
    dec_err = 1;
    return(0);
  }

  if(!dec_line(n, &c))
    return(0);

  rlen = WS_RESET_US * spus;

  //The shortest and the longest high (not one at the end of the record)
  {
    uint32 hmin = 0xFFFFFFFF, hmax = 0;

    for(i = 1; i < n; i++)
    {
      if(dec_dig[c][i - 1] || !dec_dig[c][i])
        continue;

      for(a = i; (a < n) && dec_dig[c][a]; a++);

      if(a >= n)
        break;

      if((a - i) < hmin) hmin = a - i;
      if((a - i) > hmax) hmax = a - i;
      i = a;
    }

    //Two lengths when the longest is 1.5 times the shortest and more: the limit between them (0 = by the bit time)
    lim = ((hmax != 0) && ((2 * hmax) >= (3 * hmin))) ? ((hmin + hmax) / 2) : 0;
  }

  //The record starts in a RESET: the first bit is LED 1
  for(i = 0; (i < n) && !dec_dig[c][i]; i++);

  if((double)i >= rlen)
    inframe = 1;

  for(i = 1; i < n; i++)
  {
    //A rising edge at i
    if(dec_dig[c][i - 1] || !dec_dig[c][i])
      continue;

    for(a = i; (a < n) && dec_dig[c][a]; a++);

    if(a >= n)
      break;

    for(r = a; (r < n) && !dec_dig[c][r]; r++);

    high = a - i;
    low  = r - a;

    //The bit: the high against the time to the next rising edge; the last bit of a frame takes the bit time before it
    if((r < n) && ((double)low < rlen))
      period = r - i;
    else
      period = per ? per : (uint32)(1.25 * spus);

    if(inframe)
    {
      bit = lim ? (high > lim) : ((5 * high) > (2 * period));

      if(bits == 0)
        start = i;

      v = (v << 1) | bit;
      bits++;

      if((r < n) && ((double)low < rlen))
        per = period;

      if(bits == nb)
      {
        led++;
        i2c_add(DEC_EV_WSLED, (int32)start, (int32)(i + period), (uint8)(v >> (nb - 8)), 0, 0);

        if(i2c_nev && (i2c_ev[i2c_nev - 1].type == DEC_EV_WSLED) && (i2c_ev[i2c_nev - 1].i0 == (int32)start))     //added (not full)
        {
          i2c_ev[i2c_nev - 1].v16  = (uint16)(v >> (nb - 24));
          i2c_ev[i2c_nev - 1].a10  = (uint16)((nb == 32) ? (v & 0xFF) : 0);
          i2c_ev[i2c_nev - 1].chk  = (uint16)led;
          i2c_ev[i2c_nev - 1].line = (uint8)nb;
        }

        bits = 0;
        v    = 0;
      }
    }

    //A RESET (or the end of the record): the end of the frame
    if((r >= n) || ((double)low >= rlen))
    {
      if(inframe && bits)
      {
        //The frame ended inside an LED: its bits so far, left aligned
        v <<= (nb - bits);
        led++;
        i2c_add(DEC_EV_WSLED, (int32)start, (int32)(i + period), (uint8)(v >> (nb - 8)), 0, 0);

        if(i2c_nev && (i2c_ev[i2c_nev - 1].type == DEC_EV_WSLED) && (i2c_ev[i2c_nev - 1].i0 == (int32)start))
        {
          i2c_ev[i2c_nev - 1].v16   = (uint16)(v >> (nb - 24));
          i2c_ev[i2c_nev - 1].a10   = (uint16)((nb == 32) ? (v & 0xFF) : 0);
          i2c_ev[i2c_nev - 1].chk   = (uint16)led;
          i2c_ev[i2c_nev - 1].line  = (uint8)bits;
          i2c_ev[i2c_nev - 1].flags = WS_FL_PART;
        }
      }

      if(r >= n)
        break;

      i2c_add(DEC_EV_WSRESET, (int32)a, (int32)r, 0, 0, 0);

      if(i2c_nev && (i2c_ev[i2c_nev - 1].type == DEC_EV_WSRESET) && (i2c_ev[i2c_nev - 1].i0 == (int32)a))
      {
        i2c_ev[i2c_nev - 1].v16   = (uint16)((low > 0xFFFF) ? 0xFFFF : low);
        i2c_ev[i2c_nev - 1].flags = ((double)low < (WS_RESET_OK_US * spus)) ? WS_FL_SHORT : 0;
      }

      inframe = 1;
      bits    = 0;
      v       = 0;
      led     = 0;
    }

    i = r - 1;
  }

  return(1);
}

static char *i2ct_num(char *p, uint32 v, uint32 bits, uint32 fmt);

//v1.01d2: the colour of an LED event in RGB (and W of GRBW)
static void ws_rgbw(const I2CEVENT *ev, uint32 *rgb, uint32 *w)
{
  uint32 b0 = ev->value, b1 = ev->v16 >> 8, b2 = ev->v16 & 0xFF;

  *w = ev->a10 & 0xFF;

  if(scope_ws_order == 1)
    *rgb = (b0 << 16) | (b1 << 8) | b2;     //RGB
  else
    *rgb = (b1 << 16) | (b0 << 8) | b2;     //GRB, GRBW
}

//v1.01d2: the colour of an LED as text in the format of the data (t of 40): HEX 0xRRGGBB(WW), DEC R,G,B(,W), BIN
//the bytes R G B (W) with a space between
static char *ws_value_text(char *t, const I2CEVENT *ev, uint32 fmt)
{
  uint32 rgb, w, k, nb = (scope_ws_order == 2) ? 4 : 3, by[4];
  char  *q = t;

  ws_rgbw(ev, &rgb, &w);
  by[0] = rgb >> 16;
  by[1] = (rgb >> 8) & 0xFF;
  by[2] = rgb & 0xFF;
  by[3] = w;

  if(fmt == 1)
  {
    for(k = 0; k < nb; k++)
    {
      if(k) *q++ = ',';
      q = scope_print_decimal(q, (int32)by[k], 0, 0);
    }
  }
  else if(fmt == 2)
  {
    for(k = 0; k < nb; k++)
    {
      if(k) *q++ = ' ';
      q = i2ct_num(q, by[k], 8, 2);
    }
  }
  else
  {
    *q++ = '0';
    *q++ = 'x';

    for(k = 0; k < nb; k++)
    {
      *q++ = i2c_hexd[by[k] >> 4];
      *q++ = i2c_hexd[by[k] & 15];
    }
  }

  *q = 0;
  return(q);
}

#if 0     //v1.01d8: the IR decoder with the protocols of the files (below)
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d7: the IR remote control decoder: the output of an IR receiver (TSOP382xx and the like) on CH1 (CH2 with Swap).
//The idle level is the level of the longest run of the record, the other level is a mark (a burst of the carrier). An
//idle gap shorter than IR_CARRIER_US inside a mark is its carrier (a probe on the LED itself), a mark shorter than
//IR_SPIKE_US is noise. Marks closer than IR_GAP_US make a burst (a frame). Auto decodes a burst by its leader: NEC
//9 + 4.5 ms (the repeat code 9 + 2.25 ms), Samsung 4.5 + 4.5 ms, Sony 2.4 + 0.6 ms, RC6 2.67 + 0.89 ms, RC5 (Manchester,
//no leader) a first mark of 0.89 or 1.78 ms. A chosen protocol decodes only that one; Off lists the marks and spaces.
//A burst not decoded is one row "unknown" with its first mark and space (no made up values).
#define IR_MAX_MARKS    600
#define IR_CARRIER_US   100.0
#define IR_SPIKE_US     60.0
#define IR_GAP_US       7000.0
#define IR_MIN_SPUS     0.02         //samples per us: 20 kSa/s at least (50 us a sample)
#define IR_REPEAT_US    200000.0     //the same frame again within 200 ms: a repeat (key held)

static int32  ir_m0[IR_MAX_MARKS], ir_m1[IR_MAX_MARKS];     //the marks: first sample, first sample after it
static uint32 ir_nm;
static double ir_spus;                                       //samples per us of the record

static char *i2ct_num(char *p, uint32 v, uint32 bits, uint32 fmt);
static char *i2c_str(char *p, const char *s, char *end);
extern uint8 scope_i2c_fmt_addr;
extern uint8 scope_i2c_fmt_data;

//The length of mark k / the space after it in us (the space after the last mark: a very long one)
static double ir_mark_us(uint32 k)
{
  return((double)(ir_m1[k] - ir_m0[k]) / ir_spus);
}

static double ir_space_us(uint32 k)
{
  return(((k + 1) < ir_nm) ? ((double)(ir_m0[k + 1] - ir_m1[k]) / ir_spus) : 1e9);
}

static uint32 ir_in(double v, double lo, double hi)
{
  return((v >= lo) && (v <= hi));
}

static uint16 ir_us16(double us)
{
  return((us >= 65535.0) ? 0xFFFF : (uint16)(us + 0.5));
}

//The marks of the record into ir_m0 / ir_m1: 0 when there is no line or no edge
static uint32 ir_marks(uint32 n, uint32 c)
{
  const uint8 *d = dec_dig[c];
  uint32 i, s, e, g, run, best = 0, idle = 1, carr = (uint32)(IR_CARRIER_US * ir_spus), spike = (uint32)(IR_SPIKE_US * ir_spus);

  //The idle level: the level of the longest run
  for(i = 0, s = 0; i <= n; i++)
  {
    if((i == n) || (d[i] != d[s]))
    {
      run = i - s;

      if(run > best)
      {
        best = run;
        idle = d[s];
      }

      s = i;
    }
  }

  if(best >= n)
    return(0);

  ir_nm = 0;

  for(i = 0; i < n; )
  {
    if(d[i] == idle)
    {
      i++;
      continue;
    }

    //A mark from s; idle gaps of the carrier inside it are taken in
    s = i;
    e = i;

    while(1)
    {
      while((e < n) && (d[e] != idle))
        e++;

      for(g = e; (g < n) && (d[g] == idle) && ((g - e) <= carr); g++);

      if((g < n) && (d[g] != idle) && ((g - e) <= carr))
      {
        e = g;
        continue;
      }

      break;
    }

    //Not cut by the start or the end of the record, not a spike
    if((s > 0) && (e < n) && ((e - s) > spike) && (ir_nm < IR_MAX_MARKS))
    {
      ir_m0[ir_nm] = (int32)s;
      ir_m1[ir_nm] = (int32)e;
      ir_nm++;
    }

    i = e;
  }

  return(ir_nm != 0);
}

//The bits of NEC / Samsung (pulse distance: a mark of 560 us, a space of 560 us = 0, 1690 us = 1, LSB first) from mark
//k0 + 1 on; the bits got, *v the 32 bits, *bad set when a timing is wrong
static uint32 ir_distance_bits(uint32 k0, uint32 k1, uint32 *v, uint32 *bad)
{
  uint32 b, k;
  double m, sp;

  *v = 0;

  for(b = 0; b < 32; b++)
  {
    k = k0 + 1 + b;

    if((k + 1) >= k1)     //the bit needs the mark after its space
      break;

    m  = ir_mark_us(k);
    sp = ir_space_us(k);

    if(!ir_in(m, 250.0, 1000.0) || !(ir_in(sp, 250.0, 950.0) || ir_in(sp, 1200.0, 2300.0)))
      *bad = 1;

    if(sp > 1120.0)
      *v |= 1u << b;
  }

  return(b);
}

//The halves of a Manchester code (RC5 / RC6) from the marks k0 .. k1 - 1 and the spaces between them, each run a whole
//number (1 .. maxh) of the half bit t; the first nh halves already in h. d: what the receiver added to every mark (and
//took from every space), taken away first. The halves got (up to hmax), *bad on a wrong run
static uint32 ir_halves(uint32 k0, uint32 k1, double t, double d, uint32 maxh, uint8 *h, uint32 nh, uint32 hmax, uint32 *bad)
{
  uint32 k, r, q, lv;
  double len;

  for(k = k0; k < k1; k++)
  {
    for(lv = 1; lv != 2; lv = (lv == 1) ? 0 : 2)
    {
      if(!lv && ((k + 1) >= k1))     //the space after the last mark is the idle
        break;

      len = lv ? (ir_mark_us(k) - d) : (ir_space_us(k) + d);
      q   = (len > 0.0) ? (uint32)((len / t) + 0.5) : 0;

      if((q < 1) || (q > maxh) || ((len / t) < 0.6) || (((len / t) - (double)q) > 0.45) || (((double)q - (len / t)) > 0.45))
        *bad = 1;

      if(q < 1) q = 1;
      if(q > maxh) q = maxh;

      for(r = 0; (r < q) && (nh < hmax); r++)
        h[nh++] = (uint8)lv;
    }
  }

  return(nh);
}

//The previous decoded frame (for repeats), -1 none
static int32 ir_prev_frame(void)
{
  int32 e;

  for(e = (int32)i2c_nev - 1; e >= 0; e--)
    if((i2c_ev[e].type == DEC_EV_IRFRAME) && !(i2c_ev[e].flags & (IR_FL_UNKNOWN | IR_FL_NOPREV)))
      return(e);

  return(-1);
}

//One burst (marks k0 .. k1 - 1) decoded as the chosen protocol (Auto: by its leader) into one row
static void ir_frame(uint32 k0, uint32 k1)
{
  double   l = ir_mark_us(k0), s0 = ir_space_us(k0);
  uint32   p = scope_ir_proto, v = 0, bad = 0, nb = 0, addr = 0, cmd = 0, ab = 8, cb = 8, tog = 0, fl = 0, i;
  int32    pe = -1;
  I2CEVENT *ev;

  if(i2c_nev >= I2C_MAX_EV)
    return;

  //Auto: the protocol by the leader
  if(p == IRP_AUTO)
  {
    if(ir_in(l, 7000.0, 11000.0) && (ir_in(s0, 3500.0, 5500.0) || ir_in(s0, 1700.0, 2900.0)))
      p = IRP_NEC;
    else if(ir_in(l, 3500.0, 5500.0) && ir_in(s0, 3500.0, 5500.0))
      p = IRP_SAMSUNG;
    //Sony 2400 + 600 us, RC6 2666 + 889 us: told apart by the sum (a receiver makes the marks longer and the spaces
    //shorter by the same time)
    else if(ir_in(l, 1900.0, 3300.0) && ir_in(s0, 200.0, 1200.0) && ((l + s0) < 3280.0))
      p = IRP_SONY;
    else if(ir_in(l, 1900.0, 3300.0) && ir_in(s0, 200.0, 1200.0))
      p = IRP_RC6;
    else if(ir_in(l, 600.0, 2100.0))
      p = IRP_RC5;
  }

  if(((p == IRP_NEC) || (p == IRP_NECX)) && ir_in(l, 7000.0, 11000.0) && ir_in(s0, 1700.0, 2900.0))
  {
    //The NEC repeat code: the values of the frame before it
    fl = IR_FL_REPEAT;
    pe = ir_prev_frame();

    if((pe >= 0) && ((i2c_ev[pe].line == IRP_NEC) || (i2c_ev[pe].line == IRP_NECX)))
    {
      addr = i2c_ev[pe].v16;
      cmd  = i2c_ev[pe].a10;
      ab   = i2c_ev[pe].ack;
      cb   = i2c_ev[pe].addr;
      p    = i2c_ev[pe].line;
    }
    else
      fl |= IR_FL_NOPREV;

    if((k1 - k0) != 2)
      fl |= IR_FL_BITS;
  }
  else if(((p == IRP_NEC) || (p == IRP_NECX)) && ir_in(l, 7000.0, 11000.0) && ir_in(s0, 3500.0, 5500.0))
  {
    nb = ir_distance_bits(k0, k1, &v, &bad);

    //Auto: NEC when the second byte is the inverted address, else NEC Ext (16 bit address)
    if((scope_ir_proto == IRP_AUTO) && (nb == 32))
      p = ((((v >> 8) ^ v) & 0xFF) == 0xFF) ? IRP_NEC : IRP_NECX;

    if(p == IRP_NEC)
    {
      addr = v & 0xFF;

      if((nb == 32) && ((((v >> 8) ^ v) & 0xFF) != 0xFF))
        fl |= IR_FL_INV;
    }
    else
    {
      addr = v & 0xFFFF;
      ab   = 16;
    }

    cmd = (v >> 16) & 0xFF;

    if((nb == 32) && ((((v >> 24) ^ (v >> 16)) & 0xFF) != 0xFF))
      fl |= IR_FL_INV;

    if(bad || (nb != 32) || ((k1 - k0) != 34))
      fl |= IR_FL_BITS;
  }
  else if((p == IRP_SAMSUNG) && ir_in(l, 3500.0, 5500.0) && ir_in(s0, 3500.0, 5500.0))
  {
    nb = ir_distance_bits(k0, k1, &v, &bad);

    //The address byte twice (else a 16 bit custom code), the command and its inverse
    if(((v >> 8) & 0xFF) == (v & 0xFF))
      addr = v & 0xFF;
    else
    {
      addr = v & 0xFFFF;
      ab   = 16;
    }

    cmd = (v >> 16) & 0xFF;

    if((nb == 32) && ((((v >> 24) ^ (v >> 16)) & 0xFF) != 0xFF))
      fl |= IR_FL_INV;

    if(bad || (nb != 32) || ((k1 - k0) != 34))
      fl |= IR_FL_BITS;
  }
  else if((p == IRP_SONY) && ir_in(l, 1900.0, 3300.0) && ir_in(s0, 200.0, 1200.0) && ((l + s0) < 3280.0))
  {
    //Pulse width: a mark of 1200 us = 1, 600 us = 0, spaces of 600 us, LSB first: 7 command bits, then 5 (12 bit),
    //8 (15 bit) or 5 + 8 (20 bit) address bits
    for(i = k0 + 1; (i < k1) && (nb < 20); i++, nb++)
    {
      double m = ir_mark_us(i);

      if(!(ir_in(m, 350.0, 900.0) || ir_in(m, 900.0, 1600.0)) || (((i + 1) < k1) && !ir_in(ir_space_us(i), 300.0, 950.0)))
        bad = 1;

      if(m > 900.0)
        v |= 1u << nb;
    }

    cmd = v & 0x7F;
    cb  = 7;

    if(nb == 15)
    {
      addr = (v >> 7) & 0xFF;
      ab   = 8;
    }
    else
    {
      addr = (v >> 7) & 0x1F;
      ab   = 5;

      if(nb == 20)
        tog = (v >> 12) & 0xFF;     //the extended bits
    }

    if(bad || (i < k1) || ((nb != 12) && (nb != 15) && (nb != 20)))
      fl |= IR_FL_BITS;
  }
  else if((p == IRP_RC6) && ir_in(l, 1900.0, 3300.0) && ir_in(s0, 200.0, 1200.0) && ((l + s0) >= 3280.0))
  {
    //Manchester with t = 444 us (1 = mark then space): the start bit 1, 3 mode bits, the toggle (trailer) bit of two
    //t a half, then the data (16 bits in mode 0: address, command)
    static uint8 h[96];
    uint32 nh, pos, m;

    //The receiver's stretch of the marks from the leader (6 t mark, 2 t space)
    nh = ir_halves(k0 + 1, k1, 444.0, ((l - 2666.0) + (889.0 - s0)) / 2.0, 3, h, 0, 95, &bad);

    if(nh & 1)
      h[nh++] = 0;

    m = 0;

    if((nh < 12) || (h[0] != 1) || (h[1] != 0))
      bad = 1;
    else
    {
      for(i = 0; i < 3; i++)
      {
        if(h[2 + (2 * i)] == h[3 + (2 * i)])
          bad = 1;

        m = (m << 1) | h[2 + (2 * i)];
      }

      if((h[8] != h[9]) || (h[10] != h[11]) || (h[8] == h[10]))
        bad = 1;

      tog = h[8];

      for(pos = 12; ((pos + 1) < nh) && (nb < 32); pos += 2, nb++)
      {
        if(h[pos] == h[pos + 1])
          bad = 1;

        v = (v << 1) | h[pos];
      }
    }

    //Mode 0: 8 address + 8 command bits; other modes (6A: 32 bits): the last 8 or 16 bits the command
    cb   = (nb > 16) ? 16 : 8;
    ab   = (nb > cb) ? (nb - cb) : 0;
    cmd  = v & ((1u << cb) - 1);
    addr = (ab < 32) ? ((v >> cb) & ((1u << ab) - 1)) : 0;
    nb  |= m << 8;     //the mode above the bit count (for the Info)

    if(bad || ((nb & 0xFF) < 16))
      fl |= IR_FL_BITS;
  }
  else if((p == IRP_RC5) && ir_in(l, 600.0, 2100.0))
  {
    //Manchester with t = 889 us (1 = space then mark), 14 bits: S1 S2 T A4..A0 C5..C0; the first space is the idle
    static uint8 h[40];
    uint32 nh;

    //The receiver's stretch of the marks: their mean difference from whole halves
    {
      double dsum = 0.0, m;
      uint32 q;

      for(i = k0; i < k1; i++)
      {
        m = ir_mark_us(i);
        q = (uint32)((m / 889.0) + 0.5);
        dsum += m - (889.0 * (double)(q ? q : 1));
      }

      h[0] = 0;
      nh = ir_halves(k0, k1, 889.0, dsum / (double)(k1 - k0), 2, h, 1, 39, &bad);
    }

    while(nh < 28)
      h[nh++] = 0;

    if(nh > 28)
      bad = 1;

    for(i = 0; i < 14; i++)
    {
      if(h[2 * i] == h[(2 * i) + 1])
        bad = 1;

      v = (v << 1) | h[(2 * i) + 1];
    }

    nb   = 14;
    tog  = (v >> 11) & 1;
    addr = (v >> 6) & 0x1F;
    cmd  = v & 0x3F;
    ab   = 5;
    cb   = 6;

    //RC5X: S2 is the inverted bit 6 of the command
    if(!((v >> 12) & 1))
    {
      cmd |= 0x40;
      cb   = 7;
      fl  |= IR_FL_RC5X;
    }

    if(bad || !((v >> 13) & 1))
      fl |= IR_FL_BITS;
  }
  else
  {
    //Unknown (or not the chosen protocol): the first mark and space, the number of marks
    i2c_add(DEC_EV_IRFRAME, ir_m0[k0], ir_m1[k1 - 1], 0, 0, 0);
    ev = &i2c_ev[i2c_nev - 1];
    ev->line  = (uint8)scope_ir_proto;
    ev->flags = IR_FL_UNKNOWN;
    ev->v16   = ir_us16(l);
    ev->a10   = ir_us16(s0);
    ev->chk   = (uint16)(k1 - k0);
    return;
  }

  if(i2c_nev >= I2C_MAX_EV)
    return;

  //The same frame again soon after the one before it: a repeat (the key held)
  if(!(fl & (IR_FL_REPEAT | IR_FL_ERRORS)) && ((pe = ir_prev_frame()) >= 0))
  {
    ev = &i2c_ev[pe];

    if((ev->line == p) && (ev->v16 == addr) && (ev->a10 == cmd) && (ev->value == tog) && !(ev->flags & IR_FL_ERRORS) &&
       (((double)(ir_m0[k0] - ev->i1) / ir_spus) < IR_REPEAT_US))
      fl |= IR_FL_REPEAT;
  }

  i2c_add(DEC_EV_IRFRAME, ir_m0[k0], ir_m1[k1 - 1], (uint8)tog, (uint8)ab, (uint8)cb);
  ev = &i2c_ev[i2c_nev - 1];
  ev->line  = (uint8)p;
  ev->v16   = (uint16)addr;
  ev->a10   = (uint16)cmd;
  ev->chk   = (uint16)nb;
  ev->flags = (uint8)fl;
}

static uint32 ir_decode(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, k, k0;
  uint32 gap;
  I2CEVENT *ev;

  i2c_nev = 0;
  dec_err = 0;
  ir_nm   = 0;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  ir_spus = (double)sample_rate[sr] / 1000000.0;

  if(ir_spus < IR_MIN_SPUS)
  {
    dec_err = 1;
    return(0);
  }

  if(!dec_line(n, &c) || !ir_marks(n, c))
    return(0);

  gap = (uint32)(IR_GAP_US * ir_spus);

  for(k0 = 0; k0 < ir_nm; k0 = k)
  {
    //The burst: the marks up to a space longer than IR_GAP_US
    for(k = k0 + 1; (k < ir_nm) && ((uint32)(ir_m0[k] - ir_m1[k - 1]) <= gap); k++);

    if(scope_ir_proto != IRP_OFF)
    {
      ir_frame(k0, k);
      continue;
    }

    //Off: each mark with the space after it
    for(c = k0; (c < k) && (i2c_nev < I2C_MAX_EV); c++)
    {
      i2c_add((c == k0) ? DEC_EV_IRBURST : DEC_EV_IRPULSE, ir_m0[c], ir_m1[c], 0, 0, 0);
      ev = &i2c_ev[i2c_nev - 1];
      ev->v16 = ir_us16(ir_mark_us(c));
      ev->a10 = ((c + 1) < k) ? ir_us16(ir_space_us(c)) : 0xFFFF;
      ev->chk = (uint16)(c - k0 + 1);
    }
  }

  return(1);
}

//A length in us as text: "560 us", above 10 ms "12.3 ms"
static char *ir_us_text(char *p, uint32 us, char *end)
{
  if(us < 10000)
    return(i2c_str(scope_print_decimal(p, (int32)us, 0, 0), " us", end));

  p = scope_print_decimal(p, (int32)(us / 1000), 0, 0);
  *p++ = '.';
  *p++ = '0' + ((us / 100) % 10);
  return(i2c_str(p, " ms", end));
}

//The name of a frame's protocol (the Event column)
static const char *ir_ev_name(const I2CEVENT *ev)
{
  if(ev->type != DEC_EV_IRFRAME)
    return("MARK");

  if(ev->flags & IR_FL_UNKNOWN)
    return("Unknown");

  if(ev->flags & IR_FL_RC5X)
    return("RC5X");

  return(ir_proto_names[ev->line % IR_CHOICES]);
}

//The address / command of a frame in the Addr / Data formats
static char *ir_addr_text(char *t, const I2CEVENT *ev)
{
  return(i2ct_num(t, ev->v16, ev->ack ? ev->ack : 8, scope_i2c_fmt_addr));
}

static char *ir_cmd_text(char *t, const I2CEVENT *ev)
{
  return(i2ct_num(t, ev->a10, ev->addr ? ev->addr : 8, scope_i2c_fmt_data));
}

//The Value of a row (t of 40): a frame "address command" (sep between them), a mark its length; empty: unknown, a
//repeat code without a frame before it
static char *ir_value_text(char *t, const I2CEVENT *ev, const char *sep)
{
  char *q = t;

  *t = 0;

  if(ev->type != DEC_EV_IRFRAME)
    return(ir_us_text(t, ev->v16, t + 39));

  if(ev->flags & (IR_FL_UNKNOWN | IR_FL_NOPREV))
    return(t);

  q = ir_addr_text(q, ev);
  q = i2c_str(q, sep, t + 39);
  return(ir_cmd_text(q, ev));
}

//The Status column
static const char *ir_status_text(const I2CEVENT *ev)
{
  if(ev->type != DEC_EV_IRFRAME)  return("");
  if(ev->flags & IR_FL_UNKNOWN)   return("Unknown");
  if(ev->flags & IR_FL_BITS)      return("Timing");
  if(ev->flags & IR_FL_INV)       return("Inverse");
  if(ev->flags & IR_FL_REPEAT)    return("Repeat");
  return("OK");
}

//The Info column (t of 64)
static void ir_info_text(char *t, const I2CEVENT *ev)
{
  char  *q, *end = t + 63;
  uint32 p = ev->line % IR_CHOICES;

  *t = 0;

  if(ev->type != DEC_EV_IRFRAME)
  {
    if(ev->a10 == 0xFFFF)
      i2c_str(t, "end of the burst", end);
    else
      ir_us_text(i2c_str(t, "space ", end), ev->a10, end);
    return;
  }

  if(ev->flags & IR_FL_UNKNOWN)
  {
    q = scope_print_decimal(t, ev->chk, 0, 0);
    q = i2c_str(q, (ev->chk == 1) ? " mark, first " : " marks, first ", end);
    q = ir_us_text(q, ev->v16, end);

    if(ev->chk > 1)
    {
      q = i2c_str(q, " + ", end);
      ir_us_text(q, ev->a10, end);
    }
    return;
  }

  if(ev->flags & IR_FL_NOPREV)
  {
    i2c_str(t, "repeat code, no frame before it", end);
    return;
  }

  q = t;

  if((p == IRP_NEC) || (p == IRP_NECX) || (p == IRP_SAMSUNG))
  {
    if((ev->flags & IR_FL_REPEAT) && (ev->chk == 0))
      q = i2c_str(q, "repeat code", end);
    else if(ev->flags & IR_FL_BITS)
      q = i2c_str(scope_print_decimal(q, ev->chk, 0, 0), " of 32 bits", end);
    else if(ev->flags & IR_FL_INV)
      q = i2c_str(q, "inverted byte wrong", end);
    else if(ev->flags & IR_FL_REPEAT)
      q = i2c_str(q, "again (key held)", end);
  }
  else if(p == IRP_SONY)
  {
    q = i2c_str(scope_print_decimal(q, ev->chk, 0, 0), " bit", end);

    if(ev->chk == 20)
    {
      q = i2c_str(q, ", ext ", end);
      q = i2ct_num(q, ev->value, 8, scope_i2c_fmt_addr);
    }

    if(ev->flags & IR_FL_REPEAT)
      q = i2c_str(q, ", again", end);
  }
  else if(p == IRP_RC6)
  {
    q = i2c_str(q, "mode ", end);
    *q++ = '0' + ((ev->chk >> 8) & 7);
    q = i2c_str(q, ", ", end);
    q = scope_print_decimal(q, ev->chk & 0xFF, 0, 0);
    q = i2c_str(q, " bits, toggle ", end);
    *q++ = '0' + (ev->value & 1);
    *q = 0;
  }
  else if(p == IRP_RC5)
  {
    q = i2c_str(q, "toggle ", end);
    *q++ = '0' + (ev->value & 1);
    *q = 0;
  }
}

//The protocol choices for the pick list (the Proto button of the List, the Protocol row of the window)
static const char *ir_choice_name(uint32 i, char *buf)
{
  static const char *const nm[IR_CHOICES] =
  {
    "Auto (by the leader)", "Off (mark / space lengths only)", "NEC (8 bit address)", "NEC Ext (16 bit address)",
    "RC5 (RC5X)", "RC6", "Samsung", "Sony (SIRC 12 / 15 / 20 bit)"
  };

  (void)buf;
  return(nm[i % IR_CHOICES]);
}

#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d8: the IR decoder with the protocols of the files of \chips\ir\protocols. The marks of the record as in v1.01d7
//(the idle level: the level of the longest run; carrier gaps shorter than IR_CARRIER_US inside a mark; spikes shorter
//than IR_SPIKE_US taken away), the carrier frequency counted from its pulses inside the marks (when the probe is on the
//LED and the sample rate shows them). A burst (marks closer than IR_GAP_US) is decoded by every good protocol file (Auto)
//or the chosen one: its LEADER (and REPEAT), the bits by the CODING (DISTANCE: the space after each mark, WIDTH: the
//mark's length, MANCHESTER: halves of HALF us, the receiver's stretch of the marks taken away), the BITS taken, the
//fields (ADDR, CMD, EXT, MODE, TOGGLE, CMDBIT) and the checks (INVERSE, EQUAL, FIXED). Auto takes the protocol that
//decodes the burst best: all bits right, the most checks passed, the leader nearest to its own.
#define IR_MAX_MARKS    600
#define IR_CARRIER_US   100.0
#define IR_SPIKE_US     60.0
#define IR_GAP_US       7000.0
#define IR_MIN_SPUS     0.02         //samples per us: 20 kSa/s at least (50 us a sample)
#define IR_REPEAT_US    200000.0     //the same frame again within 200 ms: a repeat (key held)

static int32  ir_m0[IR_MAX_MARKS], ir_m1[IR_MAX_MARKS];     //the marks: first sample, first sample after it
static uint16 ir_mp[IR_MAX_MARKS];                          //v1.01d8: the carrier pulses in the mark
static int32  ir_mspan[IR_MAX_MARKS];                       //v1.01d8: samples from its first to its last carrier pulse
static uint32 ir_nm;
static double ir_spus;                                       //samples per us of the record
static uint8  ir_bits[IR_MAX_MARKS > 128 ? 128 : IR_MAX_MARKS];

static char *i2ct_num(char *p, uint32 v, uint32 bits, uint32 fmt);
static char *i2c_str(char *p, const char *s, char *end);
static void  ir_files_load(void);
static uint32 i2cd_streq(const char *a, const char *b);
extern uint8 scope_i2c_fmt_addr;
extern uint8 scope_i2c_fmt_data;

static double ir_mark_us(uint32 k)
{
  return((double)(ir_m1[k] - ir_m0[k]) / ir_spus);
}

static double ir_space_us(uint32 k)
{
  return(((k + 1) < ir_nm) ? ((double)(ir_m0[k + 1] - ir_m1[k]) / ir_spus) : 1e9);
}

static uint32 ir_in(double v, double lo, double hi)
{
  return((v >= lo) && (v <= hi));
}

static double ir_absd(double v)
{
  return((v < 0.0) ? -v : v);
}

//A leader's mark or space near its nominal length (30 % and the receiver's 150 us)
static uint32 ir_near(double v, double nom)
{
  return(ir_absd(v - nom) <= ((0.3 * nom) + 150.0));
}

static uint16 ir_us16(double us)
{
  return((us >= 65535.0) ? 0xFFFF : (uint16)(us + 0.5));
}

//The marks of the record into ir_m0 / ir_m1 (and their carrier pulses): 0 when there is no line or no edge
static uint32 ir_marks(uint32 n, uint32 c)
{
  const uint8 *d = dec_dig[c];
  uint32 i, s, e, g, run, best = 0, idle = 1, carr = (uint32)(IR_CARRIER_US * ir_spus), spike = (uint32)(IR_SPIKE_US * ir_spus);
  uint32 np, lastp;

  //The idle level: the level of the longest run
  for(i = 0, s = 0; i <= n; i++)
  {
    if((i == n) || (d[i] != d[s]))
    {
      run = i - s;

      if(run > best)
      {
        best = run;
        idle = d[s];
      }

      s = i;
    }
  }

  if(best >= n)
    return(0);

  ir_nm = 0;

  for(i = 0; i < n; )
  {
    if(d[i] == idle)
    {
      i++;
      continue;
    }

    //A mark from s; idle gaps of the carrier inside it are taken in (each one a carrier pulse more)
    s = i;
    e = i;
    np = 1;
    lastp = i;

    while(1)
    {
      while((e < n) && (d[e] != idle))
        e++;

      for(g = e; (g < n) && (d[g] == idle) && ((g - e) <= carr); g++);

      if((g < n) && (d[g] != idle) && ((g - e) <= carr))
      {
        e = g;
        np++;
        lastp = g;
        continue;
      }

      break;
    }

    //Not cut by the start or the end of the record, not a spike
    if((s > 0) && (e < n) && ((e - s) > spike) && (ir_nm < IR_MAX_MARKS))
    {
      ir_m0[ir_nm]    = (int32)s;
      ir_m1[ir_nm]    = (int32)e;
      ir_mp[ir_nm]    = (np > 0xFFFF) ? 0xFFFF : (uint16)np;
      ir_mspan[ir_nm] = (int32)(lastp - s);
      ir_nm++;
    }

    i = e;
  }

  return(ir_nm != 0);
}

//The carrier of the marks k0 .. k1 - 1 in 0.1 kHz, 0 when its pulses are not seen (a receiver's output, a slow rate)
static uint16 ir_carrier(uint32 k0, uint32 k1)
{
  uint32 k, pulses = 0;
  double span = 0.0, khz;

  for(k = k0; k < k1; k++)
  {
    if(ir_mp[k] >= 3)
    {
      pulses += ir_mp[k] - 1;
      span   += (double)ir_mspan[k];
    }
  }

  if((pulses < 10) || (span <= 0.0))
    return(0);

  khz = ((double)pulses / span) * ir_spus * 1000.0;     //pulses per us x 1000

  return(((khz < 10.0) || (khz > 2000.0)) ? 0 : (uint16)((khz * 10.0) + 0.5));
}

//The halves of a Manchester code from the marks k0 .. k1 - 1 and the spaces between them, each run a whole number
//(1 .. maxh) of the half bit t; the first nh halves already in h. d: what the receiver added to every mark (and took
//from every space), taken away first. The halves got (up to hmax), *bad on a wrong run
static uint32 ir_halves(uint32 k0, uint32 k1, double t, double d, uint32 maxh, uint8 *h, uint32 nh, uint32 hmax, uint32 *bad)
{
  uint32 k, r, q, lv;
  double len;

  for(k = k0; k < k1; k++)
  {
    for(lv = 1; lv != 2; lv = (lv == 1) ? 0 : 2)
    {
      if(!lv && ((k + 1) >= k1))     //the space after the last mark is the idle
        break;

      len = lv ? (ir_mark_us(k) - d) : (ir_space_us(k) + d);
      q   = (len > 0.0) ? (uint32)((len / t) + 0.5) : 0;

      if((q < 1) || (q > maxh) || ((len / t) < 0.6) || (ir_absd((len / t) - (double)q) > 0.45))
        *bad = 1;

      if(q < 1) q = 1;
      if(q > maxh) q = maxh;

      for(r = 0; (r < q) && (nh < hmax); r++)
        h[nh++] = (uint8)lv;
    }
  }

  return(nh);
}

//A field of the bits (the variant for n bits, else the one for any count): its value, *len its bits (0 none)
static uint32 ir_field(const IRPROTO *p, uint32 f, uint32 n, uint32 *len)
{
  uint32 k, i, b, v = 0, use = IR_FV;

  for(k = 0; k < p->nf[f]; k++)
  {
    if(p->f[f][k].nbits == n)
      use = k;
    else if(!p->f[f][k].nbits && (use == IR_FV))
      use = k;
  }

  *len = 0;

  if(use == IR_FV)
    return(0);

  *len = p->f[f][use].len;

  for(i = 0; i < *len; i++)
  {
    k = p->f[f][use].start + i;
    b = (k < n) ? ir_bits[k] : 0;

    if(p->msb)
      v = (v << 1) | b;
    else
      v |= b << i;
  }

  return(v);
}

typedef struct
{
  int32  score;          //-1 not this protocol
  uint32 flags, n, addr, cmd, ext, mode, tog, ab, cb;
} IRRES;

//The burst k0 .. k1 - 1 decoded by the protocol p into r: its score, -1 when the leader does not fit
static int32 ir_try(const IRPROTO *p, uint32 k0, uint32 k1, IRRES *r)
{
  double l = ir_mark_us(k0), s0 = ir_space_us(k0), m, sp, th;
  uint32 first = k0, n = 0, bad = 0, k, i, len, pass = 0, fail = 0, nm = k1 - k0;
  int32  close = 0;

  memset(r, 0, sizeof(IRRES));
  r->score = -1;

  if(p->err[0])
    return(-1);

  if(p->lm)
  {
    //The repeat code (the leader of REPEAT and a stop mark)
    if(p->rm && ir_near(l, p->rm) && ir_near(s0, p->rs) && (ir_absd(s0 - p->rs) < ir_absd(s0 - p->ls)))
    {
      r->flags = IR_FL_REPEAT;

      if(nm != (p->stop ? 2u : 1u))
        r->flags |= IR_FL_BITS;

      r->score = ((r->flags & IR_FL_BITS) ? 0 : 10000) + 99 - (int32)((ir_absd(l - p->rm) * 99.0) / p->rm);
      return(r->score);
    }

    if(!ir_near(l, p->lm) || !ir_near(s0, p->ls))
      return(-1);

    close = 99 - (int32)(((ir_absd(l - p->lm) / p->lm) + (ir_absd(s0 - p->ls) / p->ls)) * 50.0);
    first = k0 + 1;
  }

  if(p->coding == IR_DISTANCE)
  {
    //Each bit a mark and the space after it; a stop mark after the last bit
    th = ((double)p->t1 + (double)p->t2) / 2.0;

    for(k = first; ((k + 1) < k1) && (n < sizeof(ir_bits)); k++)
    {
      m  = ir_mark_us(k);
      sp = ir_space_us(k);

      if(!ir_in(m, 0.45 * p->t0, (1.8 * p->t0) + 150.0))
        bad = 1;

      if(sp < th)
      {
        ir_bits[n++] = 0;
        if(sp < (0.45 * p->t1)) bad = 1;
      }
      else
      {
        ir_bits[n++] = 1;
        if(sp > ((1.4 * p->t2) + 150.0)) bad = 1;
      }
    }

    if(!p->stop && (k < k1))     //without a stop mark the last mark is a bit without its space
      bad = 1;
  }
  else if(p->coding == IR_WIDTH)
  {
    //Each bit a mark (short 0, long 1) and the space after it
    th = ((double)p->t0 + (double)p->t1) / 2.0;

    for(k = first; (k < k1) && (n < sizeof(ir_bits)); k++)
    {
      m = ir_mark_us(k);

      if(m < th)
      {
        ir_bits[n++] = 0;
        if(m < (0.45 * p->t0)) bad = 1;
      }
      else
      {
        ir_bits[n++] = 1;
        if(m > ((1.4 * p->t1) + 150.0)) bad = 1;
      }

      if(((k + 1) < k1) && !ir_in(ir_space_us(k), 0.45 * p->t2, (1.6 * p->t2) + 150.0))
        bad = 1;
    }
  }
  else
  {
    //MANCHESTER: the halves, then two a bit (four the double one); ONE=MS: a 1 is mark then space, ONE=SM space then mark
    static uint8 h[(2 * sizeof(ir_bits)) + 8];
    uint32 nh = 0, pos, need, b0;
    double t = p->t0, d = 0.0, q;

    if(p->lm)
      d = ((l - p->lm) + (p->ls - s0)) / 2.0;
    else
    {
      //No leader: the first mark is one or two halves; the receiver's stretch from the marks
      if(!ir_in(l, 0.6 * t, 2.4 * t))
        return(-1);

      for(k = k0; k < k1; k++)
      {
        m = ir_mark_us(k);
        q = (double)(uint32)((m / t) + 0.5);
        d += m - (t * ((q < 1.0) ? 1.0 : q));
      }

      d /= (double)nm;

      //A frame starts with a mark: with ONE=SM its first half (a space) is the idle
      if(!p->onems)
        h[nh++] = 0;
    }

    nh = ir_halves(first, k1, t, d, (p->dbl >= 0) ? 3 : 2, h, nh, sizeof(h) - 4, &bad);

    for(pos = 0, n = 0; (pos < nh) && (n < sizeof(ir_bits)); n++)
    {
      need = ((int32)n == p->dbl) ? 4 : 2;

      //The halves after the last mark are the idle (spaces)
      while((pos + need) > nh)
        h[nh++] = 0;

      b0 = h[pos];

      if(need == 4)
      {
        if((h[pos + 1] != b0) || (h[pos + 2] == b0) || (h[pos + 3] == b0))
          bad = 1;
      }
      else if(h[pos + 1] == b0)
        bad = 1;

      ir_bits[n] = (uint8)(p->onems ? b0 : (b0 ^ 1));
      pos += need;
    }
  }

  //The bit count
  r->n = n;

  if(p->nnb)
  {
    for(i = 0; (i < p->nnb) && (p->nb[i] != n); i++);

    if(i == p->nnb)
      bad = 1;
  }

  //The fields
  r->addr = ir_field(p, IRF_ADDR, n, &len);
  r->ab   = len ? len : 8;
  r->cmd  = ir_field(p, IRF_CMD, n, &len);
  r->cb   = len ? len : 8;
  r->ext  = ir_field(p, IRF_EXT, n, &len);
  r->mode = ir_field(p, IRF_MODE, n, &len);
  r->tog  = ir_field(p, IRF_TOGGLE, n, &len);

  for(i = 0; i < p->ncbit; i++)
  {
    if(p->cbpos[i] < n)
    {
      r->cmd |= (uint32)((ir_bits[p->cbpos[i]] ^ p->cbinv[i]) & 1) << p->cbshift[i];

      if((uint32)(p->cbshift[i] + 1) > r->cb)
        r->cb = p->cbshift[i] + 1;
    }
  }

  //The checks
  for(i = 0; i < p->nchk; i++)
  {
    uint32 ok = 1, j, x;

    for(j = 0; j < p->chk[i].len; j++)
    {
      uint32 a = p->chk[i].a + j, b = p->chk[i].b + j;

      //v1.01d8: XOR=a,len,src,src..: the bit a + j is the XOR of the bits src + j
      if(p->chk[i].eq == 2)
      {
        for(k = 0, x = 0; k < p->chk[i].nsrc; k++)
        {
          b = p->chk[i].src[k] + j;
          x ^= (b < n) ? ir_bits[b] : 2;
        }

        if((a >= n) || (x > 1) || (ir_bits[a] != x))
          ok = 0;

        continue;
      }

      if((a >= n) || (b >= n) || ((ir_bits[a] == ir_bits[b]) != (p->chk[i].eq != 0)))
        ok = 0;
    }

    if(ok) pass++;
    else   fail++;
  }

  for(i = 0; i < p->nfix; i++)
  {
    if((p->fixpos[i] < n) && (ir_bits[p->fixpos[i]] == p->fixval[i])) pass++;
    else                                                                 fail++;
  }

  if(bad)  r->flags |= IR_FL_BITS;
  if(fail) r->flags |= IR_FL_INV;

  r->score = (bad ? 0 : 10000) + ((int32)pass * 100) - ((int32)fail * 300) + close;

  if(r->score < 0)
    r->score = 0;

  return(r->score);
}

//The name of the protocol of a choice (2..), "?" none
static const char *ir_pname(uint32 c)
{
  return(((c >= 2) && ((c - 2) < irp_n)) ? irp[c - 2].name : "?");
}

//The previous decoded frame (for repeats), -1 none
static int32 ir_prev_frame(void)
{
  int32 e;

  for(e = (int32)i2c_nev - 1; e >= 0; e--)
    if((i2c_ev[e].type == DEC_EV_IRFRAME) && !(i2c_ev[e].flags & (IR_FL_UNKNOWN | IR_FL_NOPREV)))
      return(e);

  return(-1);
}

//The remote and the key of the frame e (the chosen remote, or Auto: the first one with its protocol and address; the
//others with them counted)
static void ir_resolve(uint32 e)
{
  const I2CEVENT *ev = &i2c_ev[e];
  IRX    *x = &irx[e];
  uint32  i, k;
  const char *pn;

  x->rem  = -1;
  x->key  = -1;
  x->more = 0;

  if((ev->type != DEC_EV_IRFRAME) || (ev->flags & (IR_FL_UNKNOWN | IR_FL_NOPREV)) || (scope_ir_rem == 1))
    return;

  pn = ir_pname(ev->line);

  for(i = 0; i < irr_n; i++)
  {
    if(irr[i].err[0] || !i2cd_streq(irr[i].proto, pn) || (irr[i].addr != ev->v16))
      continue;

    if((scope_ir_rem >= 2) && (i != (uint32)(scope_ir_rem - 2)))
      continue;

    if(x->rem < 0)
      x->rem = (signed char)i;
    else if(x->more < 99)
      x->more++;
  }

  if((x->rem < 0) || ((uint32)x->rem >= irr_n))
    return;

  i = (uint32)x->rem;

  for(k = 0; k < irr[i].nkeys; k++)
  {
    if(irr[i].kcode[k] == ev->a10)
    {
      x->key = (signed char)k;
      break;
    }
  }
}

//One burst (marks k0 .. k1 - 1) decoded into one row
static void ir_frame(uint32 k0, uint32 k1)
{
  IRRES    r, best;
  uint32   i, p = 0;
  int32    pe;
  I2CEVENT *ev;

  if(i2c_nev >= I2C_MAX_EV)
    return;

  memset(&best, 0, sizeof(best));
  best.score = -1;

  for(i = 0; i < irp_n; i++)
  {
    if((scope_ir_proto >= 2) && (i != (uint32)(scope_ir_proto - 2)))
      continue;

    //v1.01d8: a repeat code of several protocols (NEC, LG): the one of the frame before it
    if((ir_try(&irp[i], k0, k1, &r) >= 0) && (r.flags & IR_FL_REPEAT) && !r.n && ((pe = ir_prev_frame()) >= 0) && (i2c_ev[pe].line == (i + 2)))
      r.score += 50;

    if((r.score >= 0) && (r.score > best.score))
    {
      best = r;
      p    = i + 2;
    }
  }

  if(best.score < 0)
  {
    //Unknown (or not the chosen protocol): the first mark and space, the number of marks
    i2c_add(DEC_EV_IRFRAME, ir_m0[k0], ir_m1[k1 - 1], 0, 0, 0);
    ev = &i2c_ev[i2c_nev - 1];
    ev->line  = (uint8)scope_ir_proto;
    ev->flags = IR_FL_UNKNOWN;
    ev->v16   = ir_us16(ir_mark_us(k0));
    ev->a10   = ir_us16(ir_space_us(k0));
    ev->chk   = (uint16)(k1 - k0);
    memset(&irx[i2c_nev - 1], 0, sizeof(IRX));
    irx[i2c_nev - 1].rem   = -1;
    irx[i2c_nev - 1].key   = -1;
    irx[i2c_nev - 1].khz10 = ir_carrier(k0, k1);
    return;
  }

  //A repeat code: the values of the frame before it (of the same protocol)
  if((best.flags & IR_FL_REPEAT) && !best.n)
  {
    pe = ir_prev_frame();

    if((pe >= 0) && (i2c_ev[pe].line == p))
    {
      best.addr = i2c_ev[pe].v16;
      best.cmd  = i2c_ev[pe].a10;
      best.ab   = i2c_ev[pe].ack;
      best.cb   = i2c_ev[pe].addr;
      best.tog  = i2c_ev[pe].value;
      best.ext  = irx[pe].ext;
      best.mode = irx[pe].mode;
    }
    else
      best.flags |= IR_FL_NOPREV;
  }
  //The same frame again soon after the one before it: a repeat (the key held)
  else if(!(best.flags & IR_FL_ERRORS) && ((pe = ir_prev_frame()) >= 0))
  {
    ev = &i2c_ev[pe];

    if((ev->line == p) && (ev->v16 == best.addr) && (ev->a10 == best.cmd) && (ev->value == best.tog) && !(ev->flags & IR_FL_ERRORS) &&
       (((double)(ir_m0[k0] - ev->i1) / ir_spus) < IR_REPEAT_US))
      best.flags |= IR_FL_REPEAT;
  }

  i2c_add(DEC_EV_IRFRAME, ir_m0[k0], ir_m1[k1 - 1], (uint8)best.tog, (uint8)best.ab, (uint8)best.cb);
  ev = &i2c_ev[i2c_nev - 1];
  ev->line  = (uint8)p;
  ev->v16   = (uint16)best.addr;
  ev->a10   = (uint16)best.cmd;
  ev->chk   = (uint16)best.n;
  ev->flags = (uint8)best.flags;
  irx[i2c_nev - 1].ext   = (uint16)best.ext;
  irx[i2c_nev - 1].mode  = (uint8)best.mode;
  irx[i2c_nev - 1].khz10 = ir_carrier(k0, k1);
  ir_resolve(i2c_nev - 1);
}

static uint32 ir_decode(void)
{
  uint32 n = fpgasettings.totalsamples, sr = scopesettings.samplerate, c, k, k0;
  uint32 gap;
  I2CEVENT *ev;

  i2c_nev = 0;
  dec_err = 0;
  ir_nm   = 0;

  //The protocol and remote files once (again when the List opens)
  if(!ir_files_loaded)
    ir_files_load();

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  ir_spus = (double)sample_rate[sr] / 1000000.0;

  if(ir_spus < IR_MIN_SPUS)
  {
    dec_err = 1;
    return(0);
  }

  if(!dec_line(n, &c) || !ir_marks(n, c))
    return(0);

  gap = (uint32)(IR_GAP_US * ir_spus);

  for(k0 = 0; k0 < ir_nm; k0 = k)
  {
    //The burst: the marks up to a space longer than IR_GAP_US
    for(k = k0 + 1; (k < ir_nm) && ((uint32)(ir_m0[k] - ir_m1[k - 1]) <= gap); k++);

    if(scope_ir_proto != IRP_OFF)
    {
      ir_frame(k0, k);
      continue;
    }

    //Off: each mark with the space after it (the carrier on the first of the burst); v1.01d8: the space its own row
    for(c = k0; (c < k) && (i2c_nev < I2C_MAX_EV); c++)
    {
      i2c_add((c == k0) ? DEC_EV_IRBURST : DEC_EV_IRPULSE, ir_m0[c], ir_m1[c], 0, 0, 0);
      ev = &i2c_ev[i2c_nev - 1];
      ev->v16 = ir_us16(ir_mark_us(c));
      ev->a10 = ((c + 1) < k) ? ir_us16(ir_space_us(c)) : 0xFFFF;
      ev->chk = (uint16)(c - k0 + 1);
      memset(&irx[i2c_nev - 1], 0, sizeof(IRX));
      irx[i2c_nev - 1].rem   = -1;
      irx[i2c_nev - 1].key   = -1;
      irx[i2c_nev - 1].khz10 = (c == k0) ? ir_carrier(k0, k) : 0;

      if(((c + 1) < k) && (i2c_nev < I2C_MAX_EV))
      {
        i2c_add(DEC_EV_IRSPACE, ir_m1[c], ir_m0[c + 1], 0, 0, 0);
        ev = &i2c_ev[i2c_nev - 1];
        ev->v16 = ir_us16(ir_space_us(c));
        ev->a10 = ev->v16;
        ev->chk = (uint16)(c - k0 + 1);
        memset(&irx[i2c_nev - 1], 0, sizeof(IRX));
        irx[i2c_nev - 1].rem = -1;
        irx[i2c_nev - 1].key = -1;
      }
    }
  }

  return(1);
}

//A length in us as text: "560 us", above 10 ms "12.3 ms"
static char *ir_us_text(char *p, uint32 us, char *end)
{
  if(us < 10000)
    return(i2c_str(scope_print_decimal(p, (int32)us, 0, 0), " us", end));

  p = scope_print_decimal(p, (int32)(us / 1000), 0, 0);
  *p++ = '.';
  *p++ = '0' + ((us / 100) % 10);
  return(i2c_str(p, " ms", end));
}

//The name of a frame's protocol (the Event column)
static const char *ir_ev_name(const I2CEVENT *ev)
{
  if(ev->type == DEC_EV_IRSPACE)     //v1.01d8
    return("SPACE");

  if(ev->type != DEC_EV_IRFRAME)
    return("MARK");

  if(ev->flags & IR_FL_UNKNOWN)
    return("Unknown");

  return(ir_pname(ev->line));
}

//The address / command of a frame in the Addr / Data formats
static char *ir_addr_text(char *t, const I2CEVENT *ev)
{
  return(i2ct_num(t, ev->v16, ev->ack ? ev->ack : 8, scope_i2c_fmt_addr));
}

static char *ir_cmd_text(char *t, const I2CEVENT *ev)
{
  return(i2ct_num(t, ev->a10, ev->addr ? ev->addr : 8, scope_i2c_fmt_data));
}

//The key's name of the frame e, 0 none
static const char *ir_key_name(uint32 e)
{
  const IRX *x = &irx[e];

  if((i2c_ev[e].type != DEC_EV_IRFRAME) || (x->rem < 0) || (x->key < 0) || ((uint32)x->rem >= irr_n))
    return(0);

  return(irr[x->rem].kname[(uint8)x->key]);
}

//The Value of a row (t of 40): a frame "address command" (sep between them), a mark its length; empty: unknown, a
//repeat code without a frame before it
static char *ir_value_text(char *t, const I2CEVENT *ev, const char *sep)
{
  char *q = t;

  *t = 0;

  if(ev->type != DEC_EV_IRFRAME)
    return(ir_us_text(t, ev->v16, t + 39));

  if(ev->flags & (IR_FL_UNKNOWN | IR_FL_NOPREV))
    return(t);

  q = ir_addr_text(q, ev);
  q = i2c_str(q, sep, t + 39);
  return(ir_cmd_text(q, ev));
}

//The Status column
static const char *ir_status_text(const I2CEVENT *ev)
{
  if(ev->type != DEC_EV_IRFRAME)  return("");
  if(ev->flags & IR_FL_UNKNOWN)   return("Unknown");
  if(ev->flags & IR_FL_BITS)      return("Timing");
  if(ev->flags & IR_FL_INV)       return("Check");
  if(ev->flags & IR_FL_REPEAT)    return("Repeat");
  return("OK");
}

//The Info column of the row e (t of 64): the key's name ("Vol+ (repeat)") and the remote (+ the others with the same
//address), the protocol's details (bits, mode, toggle, ext), the carrier; Off: the space after the mark
static void ir_info_text(char *t, uint32 e)
{
  const I2CEVENT *ev = &i2c_ev[e];
  const IRX      *x = &irx[e];
  const IRPROTO  *p = ((ev->line >= 2) && ((uint32)(ev->line - 2) < irp_n)) ? &irp[ev->line - 2] : 0;
  const char     *kn = ir_key_name(e);
  char  *q = t, *end = t + 63;

  *t = 0;

  if(ev->type != DEC_EV_IRFRAME)
  {
    //v1.01d8: the space is its own row: a mark row says only the end of its burst
    if((ev->type != DEC_EV_IRSPACE) && (ev->a10 == 0xFFFF))
      q = i2c_str(t, "end of the burst", end);
  }
  else if(ev->flags & IR_FL_UNKNOWN)
  {
    q = scope_print_decimal(t, ev->chk, 0, 0);
    q = i2c_str(q, (ev->chk == 1) ? " mark, first " : " marks, first ", end);
    q = ir_us_text(q, ev->v16, end);

    if(ev->chk > 1)
    {
      q = i2c_str(q, " + ", end);
      q = ir_us_text(q, ev->a10, end);
    }
  }
  else if(ev->flags & IR_FL_NOPREV)
    q = i2c_str(t, "repeat code, no frame before it", end);
  else
  {
    //The key and the remote
    if(kn)
    {
      q = i2c_str(q, kn, end);

      if(ev->flags & IR_FL_REPEAT)
        q = i2c_str(q, " (repeat)", end);
    }
    //v1.01d8: the remote is known but this command is not in its file
    else if(x->rem >= 0)
      q = i2c_str(q, (ev->flags & IR_FL_REPEAT) ? "Not defined (repeat)" : "Not defined", end);
    else if(ev->flags & IR_FL_REPEAT)
      q = i2c_str(q, ev->chk ? "again (key held)" : "repeat code", end);

    if(x->rem >= 0)
    {
      q = i2c_str(q, (q != t) ? ", " : "", end);
      //q = i2c_str(q, irr[x->rem].shortn, end);
      q = i2c_str(q, irr[x->rem].name, end);     //v1.01d8: the full name (Dusan), not the SHORT one

      if(x->more)
      {
        q = i2c_str(q, " +", end);
        q = scope_print_decimal(q, x->more, 0, 0);
      }
    }

    //The protocol's details
    if(ev->flags & IR_FL_BITS)
    {
      q = i2c_str(q, (q != t) ? ", " : "", end);
      q = i2c_str(scope_print_decimal(q, ev->chk, 0, 0), " bits", end);
    }
    else if(ev->flags & IR_FL_INV)
      q = i2c_str(q, (q != t) ? ", check failed" : "check failed", end);
    else if(p && ev->chk)
    {
      uint32 len;

      if(p->nnb > 1)
        q = i2c_str(scope_print_decimal(i2c_str(q, (q != t) ? ", " : "", end), ev->chk, 0, 0), " bit", end);

      if((ir_field(p, IRF_MODE, ev->chk, &len), len))
      {
        q = i2c_str(q, (q != t) ? ", mode " : "mode ", end);
        q = scope_print_decimal(q, x->mode, 0, 0);
      }

      if((ir_field(p, IRF_EXT, ev->chk, &len), len))
      {
        q = i2c_str(q, (q != t) ? ", ext " : "ext ", end);
        q = i2ct_num(q, x->ext, len, scope_i2c_fmt_addr);
      }

      if((ir_field(p, IRF_TOGGLE, ev->chk, &len), len))
      {
        q = i2c_str(q, (q != t) ? ", toggle " : "toggle ", end);
        q = scope_print_decimal(q, ev->value, 0, 0);
      }
    }
  }

  //The carrier (only when its pulses were seen: a probe on the LED)
  if(x->khz10 && (ev->type != DEC_EV_IRPULSE) && (ev->type != DEC_EV_IRSPACE))
  {
    q = i2c_str(q, (q != t) ? ", " : "", end);
    q = scope_print_decimal(q, x->khz10 / 10, 0, 0);
    *q++ = '.';
    *q++ = '0' + (x->khz10 % 10);
    q = i2c_str(q, " kHz", end);
  }

  *q = 0;
}

//v1.01b1: the decoder of the chosen protocol
static uint32 dec_decode(void)
{
  i2c_band_y  = -1;
  dec_band2_y = -1;

  if(scope_dec_proto == DEC_UART)
    return(uart_decode());

  if(scope_dec_proto == DEC_SPI)
    return(spi_decode());

  //v1.01b2
  if(scope_dec_proto == DEC_1WIRE)
    return(ow_decode());

  if(scope_dec_proto == DEC_LIN)
    return(lin_decode());

#if 0     //v1.01c8: the CAN decoder
  //v1.01c3: CAN has no decoder yet: no events
  if(scope_dec_proto == DEC_CAN)
  {
    i2c_nev = 0;
    dec_err = 0;
    return(0);
  }
#endif
  if(scope_dec_proto == DEC_CAN)
    return(can_decode());

  //v1.01c9
  if(scope_dec_proto == DEC_DMX)
    return(dmx_decode());

  //v1.01d2
  if(scope_dec_proto == DEC_WS)
    return(ws_decode());

  //v1.01d7
  if(scope_dec_proto == DEC_IR)
    return(ir_decode());

  return(i2c_decode());
}

static int32 i2c_x(int32 idx)
{
  return(disp_xstart + (int32)(((double)idx - (double)disp_first_sample) / disp_sample_step));
}

#if 0     //v1.01b6: the labels of v1.01b2 (HEX / DEC of the window, one row)
//The layer, from scope_display_trace_data (after REF / MATH)
void scope_i2c_display(void)
{
  uint32 e;
  int32  x0, x1, hb, w, tw;
  char   t[12];
  I2CEVENT *ev;

  i2c_band_y  = -1;
  dec_band2_y = -1;

  if(!scope_i2c_enabled || scopesettings.long_mode || scopesettings.xymodedisplay || (disp_sample_step <= 0.0))
    return;

  //if(!i2c_decode())
  if(!dec_decode())     //v1.01b1
    return;

  display_set_font(&font_0);

  for(e = 0; e < i2c_nev; e++)
  {
    ev = &i2c_ev[e];

    //v1.01b1: UART bytes (TX band above CH1, RX above CH2), SPI frames and words (above CH2)
    //v1.01b2: 1-Wire and LIN (above their line), the bands follow Swap
    if((ev->type == DEC_EV_UART) || (ev->type == DEC_EV_SPIWORD) || (ev->type == DEC_EV_SPIFRAME) ||
       (ev->type >= DEC_EV_OWRESET))
    {
      int32 by;
      char *q;

      if(ev->type == DEC_EV_UART)
        by = (ev->line ^ scope_dec_swap) ? dec_band2_y : i2c_band_y;
      else
        by = (dec_band2_y >= 0) ? dec_band2_y : i2c_band_y;

      if(by < 0)
        continue;

      //v1.01b2: RESET (presence: green "R", none: red) and BREAK markers
      if((ev->type == DEC_EV_OWRESET) || (ev->type == DEC_EV_LINBREAK))
      {
        x0 = i2c_x(ev->i0);

        if((x0 >= disp_xstart) && (x0 <= (disp_xend - 10)))
        {
          display_set_fg_color(((ev->type == DEC_EV_LINBREAK) || (ev->flags & 1)) ? GREEN_COLOR : RED_COLOR);
          display_draw_vert_line(x0, by - 4, by + 19);
          display_text(x0 + 2, by, (ev->type == DEC_EV_LINBREAK) ? "B" : "R");
        }

        continue;
      }

      if(ev->type == DEC_EV_SPIFRAME)
      {
        x0 = i2c_x(ev->i0);

        if((x0 >= disp_xstart) && (x0 <= disp_xend))
        {
          display_set_fg_color(GREEN_COLOR);
          display_draw_vert_line(x0, by - 4, by + 19);
        }

        continue;
      }

      x0 = i2c_x(ev->i0);
      x1 = i2c_x(ev->i1);

      if((x1 < disp_xstart) || (x0 > disp_xend))
        continue;

      if(x0 < disp_xstart) x0 = disp_xstart;
      if(x1 > disp_xend)   x1 = disp_xend;

      w = x1 - x0;

      if(w < 2)
        continue;

      display_set_fg_color((ev->type == DEC_EV_UART) ? ((ev->line ^ scope_dec_swap) ? CHANNEL2_COLOR : CHANNEL1_COLOR) :
                           ((ev->type == DEC_EV_LINBYTE) && (ev->addr == 1)) ? ORANGE_COLOR :
                           ((ev->type == DEC_EV_LINBYTE) && (ev->addr == 3)) ? 0x00C080FF :
                           ((ev->type == DEC_EV_LINBYTE) && (ev->addr == 0)) ? LIGHTGREY_COLOR : 0x0040A0FF);
      display_draw_rect(x0, by, w, 16);

      q = i2c_val(t, ev->v16 & 0xFF, 2);

      if((ev->type == DEC_EV_SPIWORD) && scope_spi_16)
      {
        q = t;

        if(scope_i2c_dec)
          q = scope_print_decimal(t, ev->v16, 0, 0);
        else
        {
          *q++ = i2c_hexd[(ev->v16 >> 12) & 15];
          *q++ = i2c_hexd[(ev->v16 >> 8) & 15];
          *q++ = i2c_hexd[(ev->v16 >> 4) & 15];
          *q++ = i2c_hexd[ev->v16 & 15];
          *q = 0;
        }
      }

      tw = (int32)(q - t) * 8;

      if(w >= (tw + 4))
      {
        display_set_fg_color(ev->flags ? RED_COLOR : WHITE_COLOR);
        display_text(x0 + ((w - tw) / 2), by, t);
      }

      continue;
    }

    if(ev->type != I2C_EV_BYTE)
    {
      x0 = i2c_x(ev->i0);

      if((x0 < disp_xstart) || (x0 > (disp_xend - 8)))
        continue;

      display_set_fg_color((ev->type == I2C_EV_STOP) ? RED_COLOR : GREEN_COLOR);
      display_draw_vert_line(x0, i2c_band_y, i2c_band_y + 15);
      display_text(x0 + 2, i2c_band_y, (ev->type == I2C_EV_STOP) ? "P" : (ev->type == I2C_EV_RESTART) ? "Sr" : "S");
      continue;
    }

    //A byte: from half a bit before its first bit to half a bit after the ACK
    hb = (ev->i1 - ev->i0) / 16;
    x0 = i2c_x(ev->i0 - hb);
    x1 = i2c_x(ev->i1 + hb);

    if((x1 < disp_xstart) || (x0 > disp_xend))
      continue;

    if(x0 < disp_xstart) x0 = disp_xstart;
    if(x1 > disp_xend)   x1 = disp_xend;

    w = x1 - x0;

    if(w < 2)
      continue;

    display_set_fg_color(ev->addr ? ORANGE_COLOR : 0x0040A0FF);
    display_draw_rect(x0, i2c_band_y, w, 16);

    //v1.01a3: hex or decimal, 10 bit addresses on their second byte (the first shows "10b")
    {
      char *q;

      if(ev->addr == 2)
      {
        q = i2c_val(t, ev->a10, 3);
        *q++ = 'W';
        *q = 0;
      }
      else if(ev->addr && ev->a10 && scope_i2c_addr10)
      {
        q = t;
        *q++ = '1'; *q++ = '0'; *q++ = 'b';
        *q++ = (ev->value & 1) ? 'R' : 'W';
        *q = 0;
      }
      else if(ev->addr)
      {
        q = i2c_val(t, ev->value >> 1, 2);
        *q++ = (ev->value & 1) ? 'R' : 'W';
        *q = 0;
      }
      else
        q = i2c_val(t, ev->value, 2);

      tw = (int32)(q - t) * 8;
    }

    if(w >= (tw + 4))
    {
      display_set_fg_color(ev->ack ? WHITE_COLOR : RED_COLOR);
      display_text(x0 + ((w - tw) / 2), i2c_band_y, t);
    }
  }
}
#endif

//v1.01b6: the labels in the formats of the List (Addr / Data: HEX with 0x, DEC, BIN; the window's Values sets both),
//and when they are too dense to fit their boxes every second label (S / P too) one row higher, so they do not overlap
extern uint8 scope_i2c_fmt_addr;
extern uint8 scope_i2c_fmt_data;
static char *i2ct_num(char *p, uint32 v, uint32 bits, uint32 fmt);
static char *i2c_str(char *p, const char *s, char *end);     //v1.01c8: for the CAN labels

#define DEC_LEVEL_H   18
#define DEC_ROWS      4      //v1.01c0: label rows above a band (2 for the packets, 2 more for dense wide labels)

static char *dec_label_text(const I2CEVENT *ev, char *t);
static uint32 dec_ev_error(uint32 e);

//v1.01b9: the NACK of the master after the last byte it reads (the next event is P or Sr): normal, not an error
static uint32 dec_i2c_nack_normal(uint32 e)
{
  int32 k;

  if((e >= i2c_nev) || (i2c_ev[e].type != I2C_EV_BYTE) || i2c_ev[e].ack || i2c_ev[e].addr)
    return(0);

  //Marked by the List before its filter took rows away (flags bit 6 marked, bit 7 normal)
  if(i2c_ev[e].flags & 0x40)
    return((i2c_ev[e].flags & 0x80) ? 1 : 0);

  if(((e + 1) < i2c_nev) && (i2c_ev[e + 1].type != I2C_EV_STOP) && (i2c_ev[e + 1].type != I2C_EV_RESTART))
    return(0);

  //A read: the address byte of the transaction has the R bit
  for(k = (int32)e - 1; k >= 0; k--)
  {
    if(i2c_ev[k].type != I2C_EV_BYTE)
      return(0);

    if(i2c_ev[k].addr == 1)
      return(i2c_ev[k].value & 1);
  }

  return(0);
}

#if 0     //v1.01c0: BIN stays BIN (more rows instead)
//v1.01b9: a byte label in HEX (with 0x, or nox: without) when the chosen format does not fit
static char *dec_label_text_fmt(const I2CEVENT *ev, char *t, uint32 nox)
{
  uint8 fa = scope_i2c_fmt_addr, fd = scope_i2c_fmt_data;
  char *q;

  scope_i2c_fmt_addr = 0;
  scope_i2c_fmt_data = 0;
  q = dec_label_text(ev, t);
  scope_i2c_fmt_addr = fa;
  scope_i2c_fmt_data = fd;

  //Without "0x": the text moved two places to the left
  if(nox && (t[0] == '0') && (t[1] == 'x'))
  {
    char *p = t;

    while(p[2])
    {
      p[0] = p[2];
      p++;
    }

    *p = 0;
    q = p;
  }

  return(q);
}
#endif

//v1.01c8: a CAN ID in the format fmt (0 HEX with 0x: 3 or 8 digits, 1 DEC, 2 BIN: 11 bits; an extended ID in BIN is
//shown in HEX, 29 binary digits do not fit), returns the end
static char *can_id_text(char *p, uint32 id, uint32 ext, uint32 fmt)
{
  int32 k;

  if(fmt == 1)
    return(scope_print_decimal(p, (int32)id, 0, 0));

  if((fmt == 2) && !ext)
  {
    for(k = 10; k >= 0; k--)
      *p++ = ((id >> k) & 1) ? '1' : '0';

    *p = 0;
    return(p);
  }

  *p++ = '0';
  *p++ = 'x';

  for(k = ext ? 28 : 8; k >= 0; k -= 4)
    *p++ = i2c_hexd[(id >> k) & 15];

  *p = 0;
  return(p);
}

static uint32 can_ev_id(const I2CEVENT *ev)
{
  return(((uint32)ev->a10 << 16) | ev->v16);
}

//v1.01c8: the label / Value text of a CAN field (t of 24 characters), returns its end
static char *can_field_text(const I2CEVENT *ev, char *t)
{
  char *q = t;

  switch(ev->addr)
  {
    case CAN_F_ID:
      q = can_id_text(t, can_ev_id(ev), ev->flags & CAN_FL_EXT, scope_i2c_fmt_addr);

      if(ev->flags & CAN_FL_RTR)
        q = i2c_str(q, " R", t + 23);
      break;

    case CAN_F_DLC:
      //v1.01c9: FD: "FD 64" or "FD BRS 64" (the bytes), classic "DLC n"
      if(ev->a10 & CAN_FD_FDF)
      {
        q = i2c_str(t, (ev->a10 & CAN_FD_BRS) ? "FD BRS " : "FD ", t + 23);
        q = scope_print_decimal(q, can_fd_len[ev->value & 15], 0, 0);
        break;
      }

      q = i2c_str(t, "DLC ", t + 23);
      q = scope_print_decimal(q, ev->value & 15, 0, 0);
      break;

    case CAN_F_DATA: q = i2ct_num(t, ev->value, 8, scope_i2c_fmt_data); break;
    case CAN_F_CRC:  q = i2c_str(t, (ev->flags & CAN_FL_CRC) ? "CRC BAD" : "CRC OK", t + 23); break;
    case CAN_F_ACK:  q = i2c_str(t, (ev->flags & CAN_FL_NOACK) ? "NACK" : "ACK", t + 23); break;
    default:         q = i2c_str(t, (ev->flags & CAN_FL_STUFF) ? "STUFF" : "FORM", t + 23); break;
  }

  *q = 0;
  return(q);
}

//v1.01c9: a CAN CRC (15, 17 or 21 bits; computed = 1: the one the frame should have) in HEX (BIN as HEX) or DEC
static char *can_crc_text(char *t, const I2CEVENT *ev, uint32 computed)
{
  uint32 v = computed ? (ev->chk | ((uint32)ev->ack << 16)) : (ev->v16 | ((uint32)ev->line << 16)), len = ev->a10;
  int32  k;
  char  *q = t;

  if(scope_i2c_fmt_data == 1)
    return(scope_print_decimal(t, (int32)v, 0, 0));

  *q++ = '0';
  *q++ = 'x';

  for(k = (len > 16) ? 20 : 12; k >= 0; k -= 4)
    *q++ = i2c_hexd[(v >> k) & 15];

  *q = 0;
  return(q);
}

//v1.01c8: the Value column of a CAN field in the List (t of 24): the ID with X (extended) / RTR, the DLC, a data byte,
//the received CRC, ACK / NACK
static char *can_value_text(char *t, const I2CEVENT *ev)
{
  char *q;

  switch(ev->addr)
  {
    case CAN_F_ID:
      q = can_id_text(t, can_ev_id(ev), ev->flags & CAN_FL_EXT, scope_i2c_fmt_addr);
      if(ev->flags & CAN_FL_EXT) q = i2c_str(q, " X", t + 23);
      if(ev->flags & CAN_FL_RTR) q = i2c_str(q, " RTR", t + 23);
      return(q);

    //case CAN_F_DLC:  return(scope_print_decimal(t, ev->value & 15, 0, 0));
    case CAN_F_DLC:
      //v1.01c9: FD: the DLC and the bytes, "15 = 64 B"
      q = scope_print_decimal(t, ev->value & 15, 0, 0);

      if(ev->a10 & CAN_FD_FDF)
      {
        q = i2c_str(q, " = ", t + 23);
        q = scope_print_decimal(q, can_fd_len[ev->value & 15], 0, 0);
        q = i2c_str(q, " B", t + 23);
      }
      return(q);

    case CAN_F_DATA: return(i2ct_num(t, ev->value, 8, scope_i2c_fmt_data));
    //case CAN_F_CRC:  return(i2ct_num(t, ev->v16, 16, scope_i2c_fmt_data));
    case CAN_F_CRC:  return(can_crc_text(t, ev, 0));     //v1.01c9: 15, 17 or 21 bits
    case CAN_F_ACK:  return(i2c_str(t, (ev->flags & CAN_FL_NOACK) ? "NACK" : "ACK", t + 23));
    default:         return(i2c_str(t, (ev->flags & CAN_FL_STUFF) ? "STUFF" : "FORM", t + 23));
  }
}

//v1.01c9: the Event column of a DMX row: BREAK, SC (slot 0, the start code) or "Ch n"
static char *dmx_row_text(char *t, const I2CEVENT *ev, uint32 unused)
{
  (void)unused;

  if(ev->type == DEC_EV_DMXBREAK)
    return(i2c_str(t, "BREAK", t + 23));

  if(ev->v16 == 0)
    return(i2c_str(t, "SC", t + 23));

  return(scope_print_decimal(i2c_str(t, "Ch ", t + 23), ev->v16, 0, 0));
}

//v1.01c9: the Status column of a DMX row (7 characters)
static const char *dmx_status_text(const I2CEVENT *ev)
{
  if(ev->flags & DMX_FL_BREAK) return("Short");
  if(ev->flags & DMX_FL_MAB)   return("MAB");
  if(ev->flags & DMX_FL_FRAME) return("Frame");
  if(ev->flags & DMX_FL_LONG)  return(">512");
  return("OK");
}

//v1.01c8: the Status column of a CAN field
static const char *can_status_text(const I2CEVENT *ev)
{
  if(ev->flags & CAN_FL_STUFF) return("Stuff");
  if(ev->flags & CAN_FL_CRC)   return("Bad CRC");
  if(ev->flags & CAN_FL_NOACK) return("No ACK");
  if(ev->flags & CAN_FL_FORM)  return("Form");
  return((ev->addr == CAN_F_CRC) ? "CRC OK" : "OK");
}

//v1.01c8: the colour of a CAN field (label box, Event column)
static uint32 can_field_color(const I2CEVENT *ev)
{
  switch(ev->addr)
  {
    case CAN_F_ID:   return(ORANGE_COLOR);
    case CAN_F_DLC:  return(LIGHTGREY_COLOR);
    case CAN_F_CRC:  return(0x00C080FF);
    case CAN_F_ACK:  return(GREEN_COLOR);
    case CAN_F_ERR:  return(RED_COLOR);
    default:         return(0x0040A0FF);
  }
}

//The text of a byte label into t (24 characters), returns its end
//static char *dec_label_text(const I2CEVENT *ev, char *t)
static char *dec_label_text0(const I2CEVENT *ev, char *t)     //v1.01c3: dec_label_text below takes the 0x away when switched off
{
  char *q;

  //v1.01c8: CAN fields
  if(ev->type == DEC_EV_CANFIELD)
    return(can_field_text(ev, t));

  //v1.01d2: WS2812: the colour of the LED (t of 40 then)
  if(ev->type == DEC_EV_WSLED)
    return(ws_value_text(t, ev, scope_i2c_fmt_data));

  //v1.01d7: IR: a frame "address:command" ("R" a repeat code, "?" unknown), a mark its length in us
  if(ev->type == DEC_EV_IRFRAME)
  {
    if(ev->flags & IR_FL_UNKNOWN)
      return(i2c_str(t, "?", t + 23));

    if(ev->flags & IR_FL_NOPREV)
      return(i2c_str(t, "R", t + 23));

    //v1.01d8: the key's name instead (the Names button of the window), when its remote has it
    if(scope_ir_names && ir_key_name((uint32)(ev - i2c_ev)))
      return(i2c_str(t, ir_key_name((uint32)(ev - i2c_ev)), t + 23));

    return(ir_value_text(t, ev, ":"));
  }

  //if((ev->type == DEC_EV_IRPULSE) || (ev->type == DEC_EV_IRBURST))
  //  return(scope_print_decimal(t, ev->v16, 0, 0));
  //v1.01d8: the length with its unit, the spaces too
  if((ev->type == DEC_EV_IRPULSE) || (ev->type == DEC_EV_IRBURST) || (ev->type == DEC_EV_IRSPACE))
  {
    //v1.01d8: no blank before the unit ("670us", "4.5ms")
    char *q = ir_us_text(t, ev->v16, t + 23), *r, *w;

    for(r = t, w = t; *r; r++)
      if(*r != ' ')
        *w++ = *r;

    *w = 0;
    (void)q;
    return(w);
  }

  //v1.01c9: DMX: the start code as "SC 00", the channels' values
  if(ev->type == DEC_EV_DMXSLOT)
  {
    q = t;

    if(ev->v16 == 0)
      q = i2c_str(t, "SC ", t + 23);

    return(i2ct_num(q, ev->value, 8, scope_i2c_fmt_data));
  }

  if(ev->type == I2C_EV_BYTE)
  {
    //10 bit addresses on their second byte (the first shows "10b")
    if(ev->addr == 2)
    {
      q = i2ct_num(t, ev->a10, 10, scope_i2c_fmt_addr);
      *q++ = 'W';
    }
    else if(ev->addr && ev->a10 && scope_i2c_addr10)
    {
      q = t;
      *q++ = '1'; *q++ = '0'; *q++ = 'b';
      *q++ = (ev->value & 1) ? 'R' : 'W';
    }
    else if(ev->addr)
    {
      q = i2ct_num(t, ev->value >> 1, 7, scope_i2c_fmt_addr);
      *q++ = (ev->value & 1) ? 'R' : 'W';
    }
    else
      return(i2ct_num(t, ev->value, 8, scope_i2c_fmt_data));

    *q = 0;
    return(q);
  }

  if((ev->type == DEC_EV_SPIWORD) && scope_spi_16)
    return(i2ct_num(t, ev->v16, 16, scope_i2c_fmt_data));

  if(ev->type == DEC_EV_UART)
    return(i2ct_num(t, ev->v16 & 0xFF, scope_uart_7bit ? 7 : 8, scope_i2c_fmt_data));

  //v1.01d6: the LIN PID byte in the PID format
  if((ev->type == DEC_EV_LINBYTE) && (ev->addr == 1))
    return(i2ct_num(t, ev->v16 & 0xFF, 8, scope_i2c_fmt_addr));

  return(i2ct_num(t, ev->v16 & 0xFF, 8, scope_i2c_fmt_data));
}

//v1.01c3: the labels above the trace in HEX with or without "0x" (switch 0x of the decoder window, on = with 0x as
//before); the List keeps the 0x
uint8 scope_dec_hex0x = 1;

static char *dec_label_text(const I2CEVENT *ev, char *t)
{
  char *q = dec_label_text0(ev, t), *s, *d;

  if(scope_dec_hex0x)
    return(q);

  for(s = t, d = t; *s; )
  {
    if((s[0] == '0') && (s[1] == 'x'))
      s += 2;
    else
      *d++ = *s++;
  }

  *d = 0;
  return(d);
}

//v1.01c3: the decoder flags in a settings word (DEC_FLAGS_OFFSET): bit 0 labels in HEX without 0x (0 in older settings:
//with 0x)
uint16 scope_dec_flags_word(void)
{
  //return((uint16)(scope_dec_hex0x ? 0 : 1));
  //v1.01c6: bit 1 always set: the words 236..244 are clean (DEC_FLAGS_CLEAN, see scope_restore_config_data)
  return((uint16)((scope_dec_hex0x ? 0 : 1) | DEC_FLAGS_CLEAN));
}

void scope_dec_flags_set(uint16 w)
{
  scope_dec_hex0x = (w & 1) ? 0 : 1;
}

//The band of an event (screen y), -1 none; *b 0 the first band, 1 the second
static int32 dec_ev_band(const I2CEVENT *ev, uint32 *b)
{
  int32 by;

  if((ev->type <= I2C_EV_BYTE))
    by = i2c_band_y;
  else if(ev->type == DEC_EV_UART)
    by = (ev->line ^ scope_dec_swap) ? dec_band2_y : i2c_band_y;
  else
    by = (dec_band2_y >= 0) ? dec_band2_y : i2c_band_y;

  *b = ((by >= 0) && (by == dec_band2_y) && (by != i2c_band_y)) ? 1 : 0;
  return(by);
}

//The box of a byte event on the screen: 0 when not in view
static uint32 dec_ev_box(const I2CEVENT *ev, int32 *px0, int32 *pw)
{
  int32 x0, x1, hb;

  if(ev->type == I2C_EV_BYTE)
  {
    //From half a bit before its first bit to half a bit after the ACK
    hb = (ev->i1 - ev->i0) / 16;
    x0 = i2c_x(ev->i0 - hb);
    x1 = i2c_x(ev->i1 + hb);
  }
  else
  {
    x0 = i2c_x(ev->i0);
    x1 = i2c_x(ev->i1);
  }

  if((x1 < disp_xstart) || (x0 > disp_xend))
    return(0);

  if(x0 < disp_xstart) x0 = disp_xstart;
  if(x1 > disp_xend)   x1 = disp_xend;

  if((x1 - x0) < 2)
    return(0);

  *px0 = x0;
  *pw  = x1 - x0;
  return(1);
}

static uint32 dec_ev_is_box(const I2CEVENT *ev)
{
  return((ev->type == I2C_EV_BYTE) || (ev->type == DEC_EV_UART) || (ev->type == DEC_EV_SPIWORD) ||
         (ev->type == DEC_EV_OWBYTE) || (ev->type == DEC_EV_LINBYTE) ||
         (ev->type == DEC_EV_CANFIELD) ||     //v1.01c8
         (ev->type == DEC_EV_DMXSLOT) ||      //v1.01c9
         (ev->type == DEC_EV_WSLED) ||        //v1.01d2
         (ev->type == DEC_EV_IRFRAME) || (ev->type == DEC_EV_IRPULSE) || (ev->type == DEC_EV_IRBURST) ||     //v1.01d7
         (ev->type == DEC_EV_IRSPACE));      //v1.01d8
}

#if 0     //v1.01b7: v1.01b6 (every second label a row higher, the box of the byte)
//The layer, from scope_display_trace_data (after REF / MATH)
void scope_i2c_display(void)
{
  uint32 e, b, dense = 0, level[2] = { 0, 0 }, lv;
  int32  x0, w, tw, by, y;
  char   t[24], *q;
  I2CEVENT *ev;

  i2c_band_y  = -1;
  dec_band2_y = -1;

  if(!scope_i2c_enabled || scopesettings.long_mode || scopesettings.xymodedisplay || (disp_sample_step <= 0.0))
    return;

  if(!dec_decode())
    return;

  display_set_font(&font_0);

  //Dense: a label in view does not fit its box
  for(e = 0; (e < i2c_nev) && !dense; e++)
  {
    ev = &i2c_ev[e];

    if(dec_ev_is_box(ev) && dec_ev_box(ev, &x0, &w))
    {
      q  = dec_label_text(ev, t);
      tw = (int32)(q - t) * 8;

      if(w < (tw + 4))
        dense = 1;
    }
  }

  for(e = 0; e < i2c_nev; e++)
  {
    ev = &i2c_ev[e];
    by = dec_ev_band(ev, &b);

    if(by < 0)
      continue;

    //SPI frame start: a green line, no label
    if(ev->type == DEC_EV_SPIFRAME)
    {
      x0 = i2c_x(ev->i0);

      if((x0 >= disp_xstart) && (x0 <= disp_xend))
      {
        display_set_fg_color(GREEN_COLOR);
        display_draw_vert_line(x0, by - 4, by + 19);
      }

      continue;
    }

    //Markers: I2C S / Sr / P, 1-Wire RESET, LIN BREAK
    if(!dec_ev_is_box(ev))
    {
      x0 = i2c_x(ev->i0);

      if((x0 < disp_xstart) || (x0 > (disp_xend - 10)))
        continue;

      lv = dense ? (level[b]++ & 1) : 0;
      y  = by - (int32)(lv * DEC_LEVEL_H);
      if(y < 46) y = 46;

      if((ev->type == DEC_EV_OWRESET) || (ev->type == DEC_EV_LINBREAK))
      {
        display_set_fg_color(((ev->type == DEC_EV_LINBREAK) || (ev->flags & 1)) ? GREEN_COLOR : RED_COLOR);
        display_draw_vert_line(x0, y - 4, by + 19);
        display_text(x0 + 2, y, (ev->type == DEC_EV_LINBREAK) ? "B" : "R");
      }
      else
      {
        display_set_fg_color((ev->type == I2C_EV_STOP) ? RED_COLOR : GREEN_COLOR);
        display_draw_vert_line(x0, y, by + 15);
        display_text(x0 + 2, y, (ev->type == I2C_EV_STOP) ? "P" : (ev->type == I2C_EV_RESTART) ? "Sr" : "S");
      }

      continue;
    }

    if(!dec_ev_box(ev, &x0, &w))
      continue;

    lv = dense ? (level[b]++ & 1) : 0;
    y  = by - (int32)(lv * DEC_LEVEL_H);
    if(y < 46) y = 46;

    if(ev->type == I2C_EV_BYTE)
      display_set_fg_color(ev->addr ? ORANGE_COLOR : 0x0040A0FF);
    else
      display_set_fg_color((ev->type == DEC_EV_UART) ? ((ev->line ^ scope_dec_swap) ? CHANNEL2_COLOR : CHANNEL1_COLOR) :
                           ((ev->type == DEC_EV_LINBYTE) && (ev->addr == 1)) ? ORANGE_COLOR :
                           ((ev->type == DEC_EV_LINBYTE) && (ev->addr == 3)) ? 0x00C080FF :
                           ((ev->type == DEC_EV_LINBYTE) && (ev->addr == 0)) ? LIGHTGREY_COLOR : 0x0040A0FF);

    display_draw_rect(x0, y, w, 16);

    q  = dec_label_text(ev, t);
    tw = (int32)(q - t) * 8;

    //Dense: the text may be up to twice the box (the next label is a row higher or lower)
    if((w >= (tw + 4)) || (dense && ((2 * w) >= (tw + 4))))
    {
      int32 tx = x0 + ((w - tw) / 2);

      if(tx < disp_xstart)           tx = disp_xstart;
      if((tx + tw) > disp_xend)      tx = disp_xend - tw;

      display_set_fg_color(((ev->type == I2C_EV_BYTE) ? !ev->ack : ev->flags) ? RED_COLOR : WHITE_COLOR);
      display_text(tx, y, t);
    }
  }
}
#endif

//v1.01b7: the boxes as wide as their text needs (BIN did not fit), and when dense a whole packet (I2C S .. P, an SPI
//frame, 1-Wire from a RESET, LIN from a BREAK, a UART byte) on one row, the next packet on the other row. A box that
//would cover the one before it on its row keeps its own width and shows no text.
static uint32 dec_ev_packet_start(const I2CEVENT *ev)
{
  return((ev->type == I2C_EV_START) || (ev->type == DEC_EV_SPIFRAME) || (ev->type == DEC_EV_OWRESET) ||
         (ev->type == DEC_EV_LINBREAK) || (ev->type == DEC_EV_UART) ||
         (ev->type == DEC_EV_CANSOF) ||       //v1.01c8
         (ev->type == DEC_EV_DMXBREAK) ||     //v1.01c9
         (ev->type == DEC_EV_WSRESET) ||      //v1.01d2
         (ev->type == DEC_EV_IRFRAME) || (ev->type == DEC_EV_IRBURST));     //v1.01d7
}

//v1.01c8: the event that starts a numbered row group (transaction) of the List: I2C START, SPI frame, UART byte,
//1-Wire RESET, LIN BREAK, CAN SOF
static uint32 dec_ev_trn_start(uint32 type)
{
  return((type == I2C_EV_START) || (type == DEC_EV_SPIFRAME) || (type == DEC_EV_UART) || (type == DEC_EV_OWRESET) ||
         (type == DEC_EV_UARTMSG) ||     //v1.01e0
         (type == DEC_EV_LINBREAK) || (type == DEC_EV_CANSOF) ||
         (type == DEC_EV_DMXBREAK) ||    //v1.01c9
         (type == DEC_EV_WSRESET) ||     //v1.01d2
         (type == DEC_EV_IRFRAME) || (type == DEC_EV_IRBURST));     //v1.01d7
}

//The layer, from scope_display_trace_data (after REF / MATH)
void scope_i2c_display(void)
{
  uint32 e, b, dense = 0, packet[2] = { 0, 0 }, lv;
  int32  mark = 0;
  int32  x0, w, tw, by, y, bx, bw, lastend[2][DEC_ROWS] = { { -1000, -1000, -1000, -1000 }, { -1000, -1000, -1000, -1000 } };
  int32  ir_lab_end[2] = { -1000, -1000 };     //v1.01d8: IR Off: the right end of the last mark / space box
  //char   t[24], *q;
  char   t[40], *q;     //v1.01d2: the colour of a WS2812 LED in BIN (4 bytes)
  I2CEVENT *ev;

  i2c_band_y  = -1;
  dec_band2_y = -1;

  if(!scope_i2c_enabled || scopesettings.long_mode || scopesettings.xymodedisplay || (disp_sample_step <= 0.0))
    return;

  if(!dec_decode())
    return;

  //v1.01b8: the decoder trigger (I2C NACK / address): found while running -> RUN stops after this display
  if(scope_dec_trig && (scope_dec_proto == DEC_I2C) && scopesettings.runstate && !scopesettings.waveviewmode)
  {
    for(e = 0; e < i2c_nev; e++)
    {
      ev = &i2c_ev[e];

      if((ev->type == I2C_EV_BYTE) &&
         (((scope_dec_trig == 1) && !ev->ack && !dec_i2c_nack_normal(e)) ||     //v1.01b9: not the normal NACK
 ((scope_dec_trig == 2) && (ev->addr == 1) && ((ev->value >> 1) == scope_dec_trig_addr))))
      {
        dec_trig_hit = 1;
        break;
      }
    }
  }

  //v1.01c8: the CAN trigger: an error, or a frame with the ID (11 / 29 bit as chosen)
  if(scope_can_trig && (scope_dec_proto == DEC_CAN) && scopesettings.runstate && !scopesettings.waveviewmode)
  {
    for(e = 0; e < i2c_nev; e++)
    {
      ev = &i2c_ev[e];

      if(((scope_can_trig == 1) && dec_ev_error(e)) ||
         ((scope_can_trig == 2) && (ev->type == DEC_EV_CANFIELD) && (ev->addr == CAN_F_ID) &&
          (can_ev_id(ev) == (scope_can_trig_id & 0x1FFFFFFF)) && (((ev->flags & CAN_FL_EXT) ? 1u : 0u) == (scope_can_trig_id >> 31))))
      {
        dec_trig_hit = 1;
        break;
      }
    }
  }

  //v1.01d8: the IR trigger: a frame with the address (and the command of the key) of the chosen protocol
  if(scope_ir_trig && (scope_dec_proto == DEC_IR) && scopesettings.runstate && !scopesettings.waveviewmode)
  {
    for(e = 0; e < i2c_nev; e++)
    {
      ev = &i2c_ev[e];

      if((ev->type == DEC_EV_IRFRAME) && !(ev->flags & (IR_FL_UNKNOWN | IR_FL_NOPREV)) && (ev->line == scope_ir_trig_proto) &&
         (ev->v16 == scope_ir_trig_addr) && ((scope_ir_trig == 1) || (ev->a10 == scope_ir_trig_cmd)))
      {
        dec_trig_hit = 1;
        break;
      }
    }
  }

  display_set_font(&font_0);

  //Dense: a label in view does not fit its box
  for(e = 0; (e < i2c_nev) && !dense; e++)
  {
    ev = &i2c_ev[e];

    if(dec_ev_is_box(ev) && dec_ev_box(ev, &x0, &w))
    {
      q  = dec_label_text(ev, t);
      tw = (int32)(q - t) * 8;

      if(w < (tw + 4))
        dense = 1;
    }
  }

  for(e = 0; e < i2c_nev; e++)
  {
    ev = &i2c_ev[e];
    by = dec_ev_band(ev, &b);

    if(by < 0)
      continue;

    //The row of the packet (a new packet takes the other row)
    if(dense && dec_ev_packet_start(ev))
      packet[b]++;

    lv = dense ? (packet[b] & 1) : 0;
    y  = by - (int32)(lv * DEC_LEVEL_H);
    if(y < 46) y = 46;

    //SPI frame start: a green line, no label
    if(ev->type == DEC_EV_SPIFRAME)
    {
      x0 = i2c_x(ev->i0);

      if((x0 >= disp_xstart) && (x0 <= disp_xend))
      {
        display_set_fg_color(GREEN_COLOR);
        display_draw_vert_line(x0, y - 4, by + 19);
      }

      continue;
    }

    //Markers: I2C S / Sr / P, 1-Wire RESET, LIN BREAK
    if(!dec_ev_is_box(ev))
    {
      x0 = i2c_x(ev->i0);

      if((x0 < disp_xstart) || (x0 > (disp_xend - 10)))
        continue;

      //v1.01c9: the DMX BREAK as the LIN BREAK, red when it or the MAB is too short
      if(ev->type == DEC_EV_DMXBREAK)
      {
        display_set_fg_color((ev->flags & DMX_FL_ERRORS) ? RED_COLOR : GREEN_COLOR);
        display_draw_vert_line(x0, y - 4, by + 19);
        display_text(x0 + 2, y + 1, "B");
      }
      //v1.01d2: the WS2812 RESET (the end of a frame) green, yellow when shorter than 50 us
      else if(ev->type == DEC_EV_WSRESET)
      {
        display_set_fg_color((ev->flags & WS_FL_SHORT) ? YELLOW_COLOR : GREEN_COLOR);
        display_draw_vert_line(x0, y - 4, by + 19);
        display_text(x0 + 2, y + 1, "R");
      }
      else
      if((ev->type == DEC_EV_OWRESET) || (ev->type == DEC_EV_LINBREAK))
      {
        //v1.01b9: no red: a reset without presence in yellow (v1.01c0: red again, it is an error)
        display_set_fg_color(((ev->type == DEC_EV_LINBREAK) || (ev->flags & 1)) ? GREEN_COLOR : RED_COLOR);
        display_draw_vert_line(x0, y - 4, by + 19);
        display_text(x0 + 2, y + 1, (ev->type == DEC_EV_LINBREAK) ? "B" : "R");
      }
      else
      {
        //v1.01b9: P in light orange instead of red
        display_set_fg_color((ev->type == I2C_EV_STOP) ? ORANGE_COLOR : GREEN_COLOR);     //v1.01c0: P orange
        display_draw_vert_line(x0, y, by + 15);
        display_text(x0 + 2, y + 1, (ev->type == I2C_EV_STOP) ? "P" : (ev->type == I2C_EV_RESTART) ? "Sr" : "S");
      }

      continue;
    }

    if(!dec_ev_box(ev, &x0, &w))
      continue;

    //v1.01d8: IR Off: the marks in pink a row above the spaces in blue, each its length with the unit. A box at least as
    //wide as its text: centred over its mark / space, a short one wider to the sides (not closer than 2 px to the box
    //before it of the same colour); when even so it would leave its mark / space (too dense), the box as wide as it
    //and no text (a shorter time/div shows them)
    if((ev->type == DEC_EV_IRPULSE) || (ev->type == DEC_EV_IRBURST) || (ev->type == DEC_EV_IRSPACE))
    {
      uint32 sp = (ev->type == DEC_EV_IRSPACE);

      q  = dec_label_text(ev, t);
      tw = (int32)(q - t) * 8;
      y  = by - (sp ? 0 : DEC_LEVEL_H);
      if(y < 46) y = 46;

#if 0     //v1.01d9: the boxes went away from their marks one after the other when dense (below)
      bw = w;
      bx = x0;

      if(w < (tw + 4))
      {
        bw = tw + 4;
        bx = x0 + (w / 2) - (bw / 2);

        if(bx < (ir_lab_end[sp] + 2)) bx = ir_lab_end[sp] + 2;
        if(bx < disp_xstart)          bx = disp_xstart;
        if((bx + bw) > disp_xend)     bx = disp_xend - bw;

        //It must still cover its mark / space and not touch the box before it
        if((bx >= (x0 + w)) || ((bx + bw) <= x0) || (bx < (ir_lab_end[sp] + 2)))
        {
          bw = w;
          bx = x0;
          tw = -1;
        }
      }

#endif
      //v1.01d9: a wider box only between the box before it of the same colour and the next mark / space of its colour
      //(2 px from each) and always over all of its own mark / space; else as wide as it, no text
      bw = w;
      bx = x0;

      if(w < (tw + 4))
      {
        int32  lo = ir_lab_end[sp] + 2, hi = disp_xend, nx;
        uint32 k;

        //The next event of the same colour
        for(k = e + 1; k < i2c_nev; k++)
        {
          uint32 t2 = i2c_ev[k].type;

          if(((t2 == DEC_EV_IRSPACE) ? 1u : 0u) == sp)
          {
            nx = i2c_x(i2c_ev[k].i0);
            hi = nx - 2;
            break;
          }
        }

        if(lo < disp_xstart)
          lo = disp_xstart;

        bw = tw + 4;
        bx = x0 + (w / 2) - (bw / 2);

        if((bx + bw) > hi) bx = hi - bw;
        if(bx < lo)        bx = lo;

        if((bx > x0) || ((bx + bw) < (x0 + w)) || ((bx + bw) > hi) || (bw > (hi - lo)))
        {
          bw = w;
          bx = x0;
          tw = -1;
        }
      }

      display_set_fg_color(sp ? IR_SPACE_COLOR : IR_MARK_COLOR);
      display_draw_rect(bx, y, bw, 16);

      if((bx + bw) > ir_lab_end[sp])
        ir_lab_end[sp] = bx + bw;

      if(tw >= 0)
      {
        display_set_fg_color(WHITE_COLOR);
        display_text(bx + ((bw - tw) / 2), y + 1, t);
      }

      continue;
    }

    //v1.01c0: always the chosen format (BIN stays BIN). The box as wide as the text needs, centred on the byte; when
    //it would cover the box before it on the packet's row, the next row that is free (the other packet row, then
    //two more above), so every value is shown
    {
      uint32 k, row;
      static const uint8 order[2][DEC_ROWS] = { { 0, 1, 2, 3 }, { 1, 0, 2, 3 } };

      q  = dec_label_text(ev, t);
      tw = (int32)(q - t) * 8;
      bw = w;
      bx = x0;

      //v1.01c1: room for the mark (a block of a character's size) right of the text
      mark = dec_ev_error(e) ? 8 : 0;

      if(w < (tw + 4 + mark))
      {
        bw = tw + 4 + mark;
        bx = x0 + (w / 2) - (bw / 2);

        if(bx < disp_xstart)          bx = disp_xstart;
        if((bx + bw) > disp_xend)     bx = disp_xend - bw;
      }

      for(k = 0; k < DEC_ROWS; k++)
      {
        row = order[lv & 1][k];

        if(bx > lastend[b][row])
          break;
      }

      if(k < DEC_ROWS)
        lv = row;
      else
      {
        //No row free: its own width, no text
        bw = w;
        bx = x0;
        tw = -1;
      }

      y = by - (int32)(lv * DEC_LEVEL_H);
      if(y < 46) y = 46;
    }

    if(ev->type == I2C_EV_BYTE)
      display_set_fg_color(ev->addr ? ORANGE_COLOR : 0x0040A0FF);
    else if(ev->type == DEC_EV_CANFIELD)     //v1.01c8: ID orange, DLC grey, data blue, CRC violet, ACK green, error red
      display_set_fg_color(can_field_color(ev));
    else if(ev->type == DEC_EV_DMXSLOT)      //v1.01c9: the start code orange, the channels blue
      display_set_fg_color(ev->v16 ? 0x0040A0FF : ORANGE_COLOR);
    else if(ev->type == DEC_EV_WSLED)        //v1.01d2: the LEDs in the colour of the protocol
      display_set_fg_color(WS_COLOR);
    else if((ev->type == DEC_EV_IRFRAME) || (ev->type == DEC_EV_IRPULSE) || (ev->type == DEC_EV_IRBURST))     //v1.01d7
      display_set_fg_color(IR_COLOR);
    else
      display_set_fg_color((ev->type == DEC_EV_UART) ? ((ev->line ^ scope_dec_swap) ? CHANNEL2_COLOR : CHANNEL1_COLOR) :
                           ((ev->type == DEC_EV_LINBYTE) && (ev->addr == 1)) ? ORANGE_COLOR :
                           ((ev->type == DEC_EV_LINBYTE) && (ev->addr == 3)) ? 0x00C080FF :
                           ((ev->type == DEC_EV_LINBYTE) && (ev->addr == 0)) ? LIGHTGREY_COLOR : 0x0040A0FF);

    display_draw_rect(bx, y, bw, 16);
    lastend[b][lv] = bx + bw;

    if(tw >= 0)
    {
      //display_set_fg_color(((ev->type == I2C_EV_BYTE) ? !ev->ack : ev->flags) ? RED_COLOR : WHITE_COLOR);
      //display_text(bx + ((bw - tw) / 2), y, t);
      //v1.01b9: always white, one pixel lower (the digits are centred in the box)
      //v1.01c1: centred in the box without the mark
      display_set_fg_color(WHITE_COLOR);
      display_text(bx + ((bw - mark - tw) / 2), y + 1, t);
    }

    //v1.01b9: an error as a small corner instead of coloured text
    //v1.01c0: red for an error, yellow for the normal NACK after the last byte read
    //v1.01c1: a block as big as a digit (6 x 10) at the right inside the box
    if(mark && (bw >= 10))
    {
      display_set_fg_color(dec_i2c_nack_normal(e) ? YELLOW_COLOR : RED_COLOR);
      display_fill_rect(bx + bw - 8, y + 3, 6, 10);
    }
  }
}

//v1.01b8: called at the end of scope_display_trace_data: the decoder trigger found -> STOP (as the STOP button)
void scope_dec_trigger_after(void)
{
  if(!dec_trig_hit)
    return;

  dec_trig_hit = 0;

  if(!scopesettings.runstate)
    return;

  scopesettings.runstate = 0;
  scope_run_stop_text();

  if(scopesettings.rightmenustate == 0)
    scope_run_stop_button(0);
}

//v1.01b8: the decoder trigger in a settings word: bits 1..0 the mode, 14..8 the address
uint16 scope_dec_trig_word(void)
{
  return((uint16)((scope_dec_trig % 3) | ((scope_dec_trig_addr & 0x7F) << 8)));
}

void scope_dec_trig_set(uint16 w)
{
  scope_dec_trig      = (uint8)((w & 3) % 3);
  scope_dec_trig_addr = (uint8)((w >> 8) & 0x7F);

  if(!w)
    scope_dec_trig_addr = 0x68;
}

//A short tap in the trace area (statemachine): on the label band it opens the list; 1 when it did
uint32 scope_i2c_tap(int32 x, int32 y)
{
  (void)x;

  //v1.01b1: either band (UART RX / SPI above CH2)
  if(!scope_i2c_enabled ||
     (((i2c_band_y < 0) || (y < (i2c_band_y - 6 - DEC_LEVEL_H)) || (y > (i2c_band_y + 22))) &&     //v1.01b6: the upper row too
      ((dec_band2_y < 0) || (y < (dec_band2_y - 6 - DEC_LEVEL_H)) || (y > (dec_band2_y + 22)))))
    return(0);

  scope_i2c_list();
  return(1);
}

//The time of a sample index from the start of the record, as text (scope_print_value units)
static void i2c_time_text(char *buf, int32 idx)
{
  uint32 sr = scopesettings.samplerate;
  double t;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  t = (double)idx / (double)sample_rate[sr];

  if(t < 0.02)
    scope_print_value(buf, (int32)(t * 1e11), 1, "", "s");     //0.01 ns units
  else
    scope_print_value(buf, (int32)(t * 1e5), 3, "", "s");      //0.01 ms units
}

#if 0     //v1.01a4: the text list of v1.01a2 / a3, replaced by the table below
//One transaction (from event e, a START) as a text line; returns the index after it
#define I2C_LINE_MAX    100

static uint32 i2c_line(uint32 e, char *s, uint32 number)
{
  char  *p = s, *end = s + I2C_LINE_MAX - 6;
  char   t[24];
  uint32 k, started = 0;
  I2CEVENT *ev;

  //Number and time
  p = scope_print_decimal(p, number, 0, 0);
  *p++ = ' ';
  i2c_time_text(t, i2c_ev[e].i0);
  for(k = 0; t[k] && (p < end); k++) *p++ = t[k];
  while((p - s) < 14) *p++ = ' ';

  for(; e < i2c_nev; e++)
  {
    ev = &i2c_ev[e];

    if(p >= end)
    {
      //Too long for the line: the rest is skipped up to the end of the transaction
      if(ev->type == I2C_EV_STOP)
      {
        e++;
        break;
      }

      continue;
    }

    //The next transaction
    if((ev->type == I2C_EV_START) && started)
      break;

    started = 1;

    switch(ev->type)
    {
      case I2C_EV_START:   *p++ = 'S'; *p++ = ' '; break;
      case I2C_EV_RESTART: *p++ = 'S'; *p++ = 'r'; *p++ = ' '; break;
      case I2C_EV_STOP:    *p++ = 'P'; e++; *p = 0; return(e);
      default:
        //v1.01a3: hex / decimal, a 10 bit address once (on its second byte)
        if(ev->addr == 2)
        {
          p = i2c_val(p, ev->a10, 3);
          *p++ = 'W';
        }
        else if(ev->addr && ev->a10 && scope_i2c_addr10)
        {
          if(ev->value & 1)
          {
            *p++ = '1'; *p++ = '0'; *p++ = 'b'; *p++ = 'R';
          }
          else
          {
            //the address follows with the next byte
            continue;
          }
        }
        else if(ev->addr)
        {
          p = i2c_val(p, ev->value >> 1, 2);
          *p++ = (ev->value & 1) ? 'R' : 'W';
        }
        else
          p = i2c_val(p, ev->value, 2);

        *p++ = ev->ack ? '+' : '-';
        *p++ = ' ';
        break;
    }
  }

  *p = 0;
  return(e);
}

//The list screen: one transaction per row (number, time from the record start, S / Sr, address with W / R, the data
//bytes, P; '+' ACK, '-' NAK), Up / Down to scroll, Close. The record decoded once when it opens.
#define I2C_LIST_ROWS   21
#define I2C_LIST_Y0     46

static uint32 i2c_tr_start[I2C_MAX_EV];
static uint32 i2c_ntr = 0;

static void i2c_list_button(int32 x, int32 y, const char *text)
{
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rounded_rect(x, y, 66, 40, 3);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rounded_rect(x, y, 66, 40, 3);
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_3);
  display_text(x + 8, y + 12, (int8 *)text);
}

static void i2c_list_draw(uint32 top)
{
  char   s[I2C_LINE_MAX + 8];
  uint32 r, k;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 0, 800, 480);

  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  display_text(10, 10, "I2C transactions");
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_0);
  scope_print_decimal(s, i2c_ntr, 0, 0);
  display_text(180, 12, s);
  display_text(230, 12, scope_i2c_dec ? "SDA = CH1, SCL = CH2, + ACK, - NAK, time from the record start, DEC" : "SDA = CH1, SCL = CH2, + ACK, - NAK, time from the record start, HEX");

  i2c_list_button(724, 4,   "Close");
  i2c_list_button(724, 150, " Up");
  i2c_list_button(724, 300, "Down");

  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_horz_line(I2C_LIST_Y0 - 4, 4, 712);

  display_set_font(&font_0);

  if(!i2c_ntr)
  {
    display_set_fg_color(LIGHTGREY_COLOR);
    display_text(10, I2C_LIST_Y0 + 10, "No transaction in the record (SDA on CH1 and SCL on CH2, both on, STOP and look again)");
    return;
  }

  for(r = 0; (r < I2C_LIST_ROWS) && ((top + r) < i2c_ntr); r++)
  {
    i2c_line(i2c_tr_start[top + r], s, top + r + 1);

    //Lines with a NAK in red
    display_set_fg_color(WHITE_COLOR);

    for(k = 0; s[k]; k++)
      if(s[k] == '-')
        display_set_fg_color(0x00FF8080);

    s[88] = 0;
    display_text(6, I2C_LIST_Y0 + (r * 20), s);
  }
}

void scope_i2c_list(void)
{
  uint32 e, top = 0;
  int32  x, y;

  tp_i2c_wait_for_touch_release();

  //The screen is kept to come back to
  display_set_destination_buffer(displaybuffer2);
  display_copy_rect_from_screen(0, 0, 800, 480);

  i2c_decode();

  //Transactions: every START (repeated STARTs stay in their transaction)
  for(e = 0, i2c_ntr = 0; e < i2c_nev; e++)
    if(i2c_ev[e].type == I2C_EV_START)
      i2c_tr_start[i2c_ntr++] = e;

  i2c_list_draw(top);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    tp_i2c_wait_for_touch_release();

    if(x < 720)
      continue;

    if((y >= 4) && (y <= 44))
      break;

    if((y >= 150) && (y <= 190))
    {
      top = (top >= I2C_LIST_ROWS) ? (top - I2C_LIST_ROWS) : 0;
      i2c_list_draw(top);
    }
    else if((y >= 300) && (y <= 340))
    {
      if((top + I2C_LIST_ROWS) < i2c_ntr)
        top += I2C_LIST_ROWS;

      i2c_list_draw(top);
    }
  }

  display_set_source_buffer(displaybuffer2);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}
#endif     //v1.01a4: the list as a table below

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01a4: the list as a table, one row per event: # (the transaction's number on its START row), Time (from the record
//start), Event (START, ADDR, DATA, Sr, STOP), Value (address with W / R, data; HEX or DEC), Ack (ACK green, NACK red).
//The rows of a transaction share a shade, every other transaction a little lighter. Moved with the finger (drag up /
//down), a scroll bar right shows the part in view, Close top right. The text one transaction per row (v1.01a2) above.
#define I2CT_ROWS       20
#define I2CT_ROW_H      20
#define I2CT_Y0         52
//#define I2CT_X_NUM      8
//#define I2CT_X_TIME     56
//v1.01d8: the columns from Event on as wide as their texts (i2ct_columns), all moved left by i2ct_hoff when the rows
//are wider than the table (dragged left / right)
static int32 i2ct_cx[4] = { 120, 192, 360, 452 };     //Event, Value, Status, Info
static int32 i2ct_hoff  = 0;
static int32 i2ct_hmax  = 0;
#define I2CT_X_NUM      (8 - i2ct_hoff)
#define I2CT_X_TIME     (56 - i2ct_hoff)
//#define I2CT_X_EVENT    190
//#define I2CT_X_VALUE    290
//#define I2CT_X_ACK      410
//v1.01d6: narrower, one layout for all decoders (font_0 8 px: Time up to 6 characters "12.3ms", Event up to 8 "LED 1024",
//Value up to 20 "ID 101001 (11101001)" / SPI 16 bit BIN / "0x1FFFFFFF X RTR", Status up to 11 "No presence")
//#define I2CT_X_EVENT    120
//#define I2CT_X_VALUE    192
//#define I2CT_X_ACK      360
#define I2CT_X_EVENT    (i2ct_cx[0] - i2ct_hoff)     //v1.01d8
#define I2CT_X_VALUE    (i2ct_cx[1] - i2ct_hoff)
#define I2CT_X_ACK      (i2ct_cx[2] - i2ct_hoff)
#define I2CT_W          700

static uint16 i2ct_trn[I2C_MAX_EV];     //transaction number of each row (1 ..), 0 before the first START

//v1.01a5: the number format of the table's Value column, own for addresses and for data (0 HEX, 1 DEC, 2 BIN), switched
//by the two buttons in the head of the list, saved with the settings
uint8 scope_i2c_fmt_addr = 0;
uint8 scope_i2c_fmt_data = 0;

static const char *const i2ct_fmt_names[3] = { "HEX", "DEC", "BIN" };

static char *i2ct_num(char *p, uint32 v, uint32 bits, uint32 fmt)
{
  int32 b;

  if(fmt == 1)
    return(scope_print_decimal(p, (int32)v, 0, 0));

  if(fmt == 2)
  {
    for(b = (int32)bits - 1; b >= 0; b--)
      *p++ = ((v >> b) & 1) ? '1' : '0';

    *p = 0;
    return(p);
  }

  //v1.01a6: hex with 0x
  *p++ = '0';
  *p++ = 'x';

  //v1.01b1: 16 bit SPI words with 4 digits
  if(bits > 12)
    *p++ = i2c_hexd[(v >> 12) & 15];

  if(bits > 8)
    *p++ = i2c_hexd[(v >> 8) & 15];

  i2c_hex2(p, (uint8)v);
  p[2] = 0;
  return(p + 2);
}

//v1.01d6: the Value of a LIN PID: the ID (6 bits, parity off) and the PID byte as received (with the parity bits) in
//brackets, both in the PID format (scope_i2c_fmt_addr, the Addr / PID button); "ID 0x29 (0xE9)"
static char *lin_pid_text(char *t, uint32 pid, char *end)
{
  char *q = i2c_str(t, "ID ", end);

  q = i2ct_num(q, pid & 0x3F, 6, scope_i2c_fmt_addr);
  q = i2c_str(q, " (", end);
  q = i2ct_num(q, pid & 0xFF, 8, scope_i2c_fmt_addr);
  return(i2c_str(q, ")", end));
}

//v1.01a6: the format buttons right under Close, in the colours of the addresses / the data: the name and the format
#if 0     //v1.01b4: the full coloured buttons
static void i2ct_fmt_button(int32 y, const char *name, uint32 fmt, uint32 color)
{
  display_set_fg_color(color);
  display_fill_rounded_rect(720, y, 76, 48, 3);
  display_set_fg_color(BLACK_COLOR);
  display_set_font(&font_3);
  //v1.01b3: centred (were from x 730)
  display_text(758 - ((int32)scope_text_width(name) / 2), y + 5, (int8 *)name);
  display_text(758 - ((int32)scope_text_width(i2ct_fmt_names[fmt % 3]) / 2), y + 25, (int8 *)i2ct_fmt_names[fmt % 3]);
}
#endif

//v1.01b5: the buttons of the List's right column lighter: dark with an edge and the first line in the button's colour,
//70 x 44 (were 76 x 48 filled with the colour); orange when touched
#define I2CT_PB_X   724
#define I2CT_PB_W   70
#define I2CT_PB_H   44
#define I2CT_PB_FILL  0x00242C34
//v1.01d9: the places of the right column (see DEC_LIVE_Y)
#define I2CT_Y_DATA     103
#define I2CT_Y_CHIP     152
#define I2CT_Y_NEXT     201
#define I2CT_Y_FILT     250
#define I2CT_Y_SAVE     381
#define I2CT_SB_H       36

static void i2ct_pbutton(int32 y, const char *l1, const char *l2, uint32 color, uint32 active)
{
  display_set_fg_color(active ? ORANGE_COLOR : I2CT_PB_FILL);
  display_fill_rounded_rect(I2CT_PB_X, y, I2CT_PB_W, I2CT_PB_H, 3);
  display_set_fg_color(active ? ORANGE_COLOR : color);
  display_draw_rounded_rect(I2CT_PB_X, y, I2CT_PB_W, I2CT_PB_H, 3);
  display_set_font(&font_3);
  display_set_fg_color(active ? BLACK_COLOR : color);
  display_text(I2CT_PB_X + (I2CT_PB_W / 2) - ((int32)scope_text_width(l1) / 2), y + 4, (int8 *)l1);
  display_set_fg_color(active ? BLACK_COLOR : WHITE_COLOR);
  display_text(I2CT_PB_X + (I2CT_PB_W / 2) - ((int32)scope_text_width(l2) / 2), y + 23, (int8 *)l2);
}

static void i2ct_fmt_button(int32 y, const char *name, uint32 fmt, uint32 color)
{
  i2ct_pbutton(y, name, i2ct_fmt_names[fmt % 3], color, 0);
}

//v1.01b5: the right column on its own darker panel with a line to the table, the title row in a frame (information
//and messages)
#if 0     //v1.01d6: the rounded bands below
static void i2ct_frame(void)
{
  display_set_fg_color(0x00101010);
  display_fill_rect(718, 0, 82, 480);
  display_set_fg_color(0x00505860);
  display_draw_vert_line(718, 0, 479);

  display_set_fg_color(0x00182028);
  display_fill_rounded_rect(4, 2, 704, 26, 3);
  display_set_fg_color(0x00505860);
  display_draw_rounded_rect(4, 2, 704, 26, 3);
}
#endif

//v1.01d6: the screens of the List (List, Watch, Load) in rounded bands of the same kind: the title band (top), the
//table (its edge drawn by i2ct_frame_end after the rows), the bottom band and the right column of buttons as a panel.
//All three bands from x 2 to 717 (the scroll bar 708 .. 715 inside the table)
#define I2CT_BAND_X     2
#define I2CT_BAND_W     716
#define I2CT_TAB_Y      29
#define I2CT_TAB_H      426
#define I2CT_BOT_Y      456
#define I2CT_BOT_H      22
#define I2CT_EDGE       0x00505860
#define I2CT_BAND_FILL  0x00182028

static void i2ct_frame(void)
{
  display_set_fg_color(0x00101010);
  display_fill_rounded_rect(720, 2, 78, 476, 3);
  display_set_fg_color(I2CT_EDGE);
  display_draw_rounded_rect(720, 2, 78, 476, 3);

  display_set_fg_color(I2CT_BAND_FILL);
  display_fill_rounded_rect(I2CT_BAND_X, 2, I2CT_BAND_W, 26, 3);
  display_set_fg_color(I2CT_EDGE);
  display_draw_rounded_rect(I2CT_BAND_X, 2, I2CT_BAND_W, 26, 3);
}

//v1.01d6: the edge of the table and the bottom band: left the count ("15 frames"), the hint in the middle, right the
//rows in view of all rows ("21-40 / 96"); font_0 after it
static void i2ct_frame_end(uint32 n, const char *noun, uint32 top, uint32 rows, uint32 total)
{
  char   t[40], *q;
  uint32 last;
  int32  w;

  display_set_fg_color(I2CT_EDGE);
  display_draw_rounded_rect(I2CT_BAND_X, I2CT_TAB_Y, I2CT_BAND_W, I2CT_TAB_H, 3);

  display_set_fg_color(I2CT_BAND_FILL);
  display_fill_rounded_rect(I2CT_BAND_X, I2CT_BOT_Y, I2CT_BAND_W, I2CT_BOT_H, 3);
  display_set_fg_color(I2CT_EDGE);
  display_draw_rounded_rect(I2CT_BAND_X, I2CT_BOT_Y, I2CT_BAND_W, I2CT_BOT_H, 3);

  display_set_font(&font_0);

  //The count in white, the word in grey
  *scope_print_decimal(t, (int32)n, 0, 0) = 0;
  display_set_fg_color(WHITE_COLOR);
  display_text(10, I2CT_BOT_Y + 3, (int8 *)t);

  for(w = 0; t[w]; w++);

  display_set_fg_color(LIGHTGREY_COLOR);
  display_text(10 + ((w + 1) * 8), I2CT_BOT_Y + 3, (int8 *)noun);

  //The hint in the middle of the band (24 characters)
  display_set_fg_color(LIGHTGREY1_COLOR);
  //display_text(I2CT_BAND_X + (I2CT_BAND_W / 2) - (24 * 4), I2CT_BOT_Y + 3, "Drag up / down to scroll");
  //v1.01d8: left / right too when the rows are wider than the table
  if(i2ct_hmax)
    display_text(I2CT_BAND_X + (I2CT_BAND_W / 2) - (31 * 4), I2CT_BOT_Y + 3, "Drag up / down / left / right");
  else
    display_text(I2CT_BAND_X + (I2CT_BAND_W / 2) - (24 * 4), I2CT_BOT_Y + 3, "Drag up / down to scroll");

  //The rows in view, right
  if(total)
  {
    last = ((top + rows) < total) ? (top + rows) : total;
    q = scope_print_decimal(t, (int32)(top + 1), 0, 0);
    *q++ = '-';
    q = scope_print_decimal(q, (int32)last, 0, 0);
    q = i2c_str(q, " / ", t + 39);
    *scope_print_decimal(q, (int32)total, 0, 0) = 0;

    for(w = 0; t[w]; w++);

    display_set_fg_color(LIGHTGREY_COLOR);
    display_text(I2CT_BAND_X + I2CT_BAND_W - 8 - (w * 8), I2CT_BOT_Y + 3, (int8 *)t);
  }
}

//v1.01b5: Close at the top of the column in red with a light edge
//v1.01d7: 2 px lower (y 6): 3 px from the panel's edge above it, as at the sides (was 1 px)
#define I2CT_CLOSE_Y    6
#define I2CT_LAST_Y     430     //v1.01d7: the lowest button (Load / Delete) 3 px above the panel's bottom edge (was 428: 5 px)

static void i2ct_close_button(void)
{
  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(I2CT_PB_X, I2CT_CLOSE_Y, I2CT_PB_W, 36, 3);
  display_set_fg_color(0x00E08080);
  display_draw_rounded_rect(I2CT_PB_X, I2CT_CLOSE_Y, I2CT_PB_W, 36, 3);
  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(I2CT_PB_X + (I2CT_PB_W / 2) - ((int32)scope_text_width("Close") / 2), I2CT_CLOSE_Y + 10, "Close");
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01a4: the Info column of the table (chip on the address row, register / meaning on the data bytes)
//#define I2C_INFO_LEN    30
#define I2C_INFO_LEN    64     //v1.01c6: chip names up to 56 characters whole (the column shows them in font_2 when long)
//#define I2CT_X_INFO     466
//#define I2CT_X_INFO     452     //v1.01d6
#define I2CT_X_INFO     (i2ct_cx[3] - i2ct_hoff)     //v1.01d8

static char i2ct_info[I2C_MAX_EV][I2C_INFO_LEN];

static char *i2c_str(char *p, const char *s, char *end)
{
  while(*s && (p < end))
    *p++ = *s++;

  *p = 0;
  return(p);
}

#if 0     //v1.01a8: the built-in chips of v1.01a4 .. a7, replaced by the files of \i2c_chips\ below
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01a4: known chips (the first one: DS3231M, address 0x68), built in; the Info column of the table names the chip on
//its address row and the register and its meaning on each data byte. Register pointer as the chip keeps it: the first
//byte written after the address sets it, every further byte (written or read) is the next register (wraps after the
//last). At the start of the record the pointer is unknown ("?") until a write sets it.

static const char *const ds3231_regs[19] =
{
  "Seconds", "Minutes", "Hours", "Day", "Date", "Month", "Year",
  "A1 Seconds", "A1 Minutes", "A1 Hours", "A1 Day/Date", "A2 Minutes", "A2 Hours", "A2 Day/Date",
  "Control", "Status", "Aging", "Temp MSB", "Temp LSB"
};


static char *i2c_bcd(char *p, uint8 v)
{
  *p++ = '0' + ((v >> 4) & 15);
  *p++ = '0' + (v & 15);
  *p = 0;
  return(p);
}

//"Name = meaning" of a DS3231M register value
static void ds3231_info(char *buf, uint32 reg, uint8 v)
{
  char *p = buf, *end = buf + I2C_INFO_LEN - 1;

  if(reg > 18)
  {
    i2c_str(p, "?", end);
    return;
  }

  p = i2c_str(p, ds3231_regs[reg], end);
  p = i2c_str(p, " = ", end);

  switch(reg)
  {
    case 0: case 1: case 7: case 8: case 11:
      p = i2c_bcd(p, v & 0x7F);
      if((reg >= 7) && (v & 0x80)) p = i2c_str(p, " M", end);
      break;

    case 2: case 9: case 12:
      if(v & 0x40)
      {
        p = i2c_bcd(p, v & 0x1F);
        p = i2c_str(p, (v & 0x20) ? " PM" : " AM", end);
      }
      else
        p = i2c_bcd(p, v & 0x3F);

      if((reg != 2) && (v & 0x80)) p = i2c_str(p, " M", end);
      break;

    case 3:
      *p++ = '0' + (v & 7);
      *p = 0;
      break;

    case 4:
      p = i2c_bcd(p, v & 0x3F);
      break;

    case 5:
      p = i2c_bcd(p, v & 0x1F);
      if(v & 0x80) p = i2c_str(p, " C", end);
      break;

    case 6:
      p = i2c_bcd(p, v);
      break;

    case 10: case 13:
      //Day (DY/DT = 1) or date
      if(v & 0x40) { p = i2c_str(p, "day ", end); *p++ = '0' + (v & 7); *p = 0; }
      else         { p = i2c_str(p, "date ", end); p = i2c_bcd(p, v & 0x3F); }
      if(v & 0x80) p = i2c_str(p, " M", end);
      break;

    case 15:
      //Status flags that are set
      if(!(v & 0x8F)) p = i2c_str(p, "-", end);
      if(v & 0x80) p = i2c_str(p, "OSF ", end);
      if(v & 0x08) p = i2c_str(p, "EN32k ", end);
      if(v & 0x04) p = i2c_str(p, "BSY ", end);
      if(v & 0x02) p = i2c_str(p, "A2F ", end);
      if(v & 0x01) p = i2c_str(p, "A1F", end);
      break;

    case 16:
    case 17:
      {
        int32 sv = (int32)(signed char)v;

        p = scope_print_decimal(p, (sv < 0) ? -sv : sv, 0, (sv < 0) ? 1 : 0);
        *p = 0;

        if(reg == 17)
          p = i2c_str(p, " C", end);
      }
      break;

    case 18:
      //The fraction of the temperature: bits 7..6 in 0.25 C
      p = i2c_str(p, (const char *[]){ ".00 C", ".25 C", ".50 C", ".75 C" }[(v >> 6) & 3], end);
      break;

    default:
      //Control: hex
      *p++ = '0'; *p++ = 'x';
      i2c_hex2(p, v);
      p[2] = 0;
      break;
  }
}

//v1.01a7: the chip the Info column decodes (Chip button in the list, saved with the settings). Auto: 0x68 = DS3231M,
//0x50..0x57 = 24C32/64 (the EEPROM of the usual DS3231 modules); otherwise only the chosen chip at its addresses.
//24Cxx: the device address 0x50..0x57; 1 byte word address (24C01/02), 1 byte + block bits A2..A0 of the device
//address (24C04/08/16), 2 byte word address (24C32 .. 24C512). The first bytes written after the address set the
//memory address, every further byte written or read is the next address ("Write / Read [0x0123] = 0x55").
#define I2C_CHIP_AUTO     0
#define I2C_CHIP_OFF      1
#define I2C_CHIP_DS3231   2
#define I2C_CHIP_24C02    3
#define I2C_CHIP_24C16    4
#define I2C_CHIP_24C64    5
#define I2C_CHIP_24C512   6
#define I2C_CHIPS         7

uint8 scope_i2c_chip = I2C_CHIP_AUTO;

static const char *const i2c_chip_names[I2C_CHIPS] =
{
  "Auto (by address)", "Off", "DS3231M RTC (0x68)", "24C01 / 24C02 (0x50..57)", "24C04 / 08 / 16 (0x50..57)",
  "24C32 / 24C64 (0x50..57)", "24C128 / 256 / 512 (0x50..57)"
};

static const char *const i2c_chip_short[I2C_CHIPS] = { "Auto", "Off", "DS3231", "24C02", "24C16", "24C64", "24C512" };

//The chip type for a device address: I2C_CHIP_DS3231 / _24Cxx, 0 none
static uint32 i2c_chip_for(uint32 dev)
{
  uint32 c = scope_i2c_chip;

  if(c == I2C_CHIP_OFF)
    return(0);

  if(c == I2C_CHIP_AUTO)
    return((dev == 0x68) ? I2C_CHIP_DS3231 : ((dev & 0x78) == 0x50) ? I2C_CHIP_24C64 : 0);

  if(c == I2C_CHIP_DS3231)
    return((dev == 0x68) ? c : 0);

  return(((dev & 0x78) == 0x50) ? c : 0);
}

static char *i2c_hex4(char *p, uint32 v)
{
  *p++ = '0'; *p++ = 'x';
  *p++ = i2c_hexd[(v >> 12) & 15];
  *p++ = i2c_hexd[(v >> 8) & 15];
  *p++ = i2c_hexd[(v >> 4) & 15];
  *p++ = i2c_hexd[v & 15];
  *p = 0;
  return(p);
}

//The Info column for all rows
static void i2ct_annotate(void)
{
  uint32 e, bytes = 0, dev = 0, rw = 0, chip = 0;
  int32  ptr = -1, eptr = -1;
  char  *p, *end;
  I2CEVENT *ev;

  for(e = 0; e < i2c_nev; e++)
  {
    ev  = &i2c_ev[e];
    p   = i2ct_info[e];
    end = &i2ct_info[e][I2C_INFO_LEN - 1];
    *p  = 0;

    if(ev->type != I2C_EV_BYTE)
      continue;

    if(ev->addr == 1)
    {
      dev   = ev->value >> 1;
      rw    = ev->value & 1;
      bytes = 0;
      chip  = i2c_chip_for(dev);

      if(chip == I2C_CHIP_DS3231)
        i2c_str(p, "DS3231M RTC", end);
      else if(chip)
      {
        p = i2c_str(p, i2c_chip_short[chip], end);
        i2c_str(p, " EEPROM", end);
      }

      continue;
    }

    if(!chip || (ev->addr == 2))
      continue;

    if(chip == I2C_CHIP_DS3231)
    {
      if(!rw && (bytes == 0))
      {
        //The register pointer
        p = i2c_str(p, "Pointer -> ", end);

        ptr = ev->value;

        if(ptr <= 18)
          i2c_str(p, ds3231_regs[ptr], end);
      }
      else if(ptr < 0)
        i2c_str(p, "? (pointer unknown)", end);
      else
      {
        ds3231_info(p, (uint32)ptr, ev->value);
        ptr = (ptr >= 18) ? 0 : (ptr + 1);
      }
    }
    else
    {
      //24Cxx: the memory address phase of a write, then the bytes
      uint32 two = (chip == I2C_CHIP_24C64) || (chip == I2C_CHIP_24C512);

      if(!rw && (bytes == 0))
      {
        if(two)
        {
          eptr = ev->value << 8;
          p = i2c_str(p, "Addr high ", end);
          i2ct_num(p, ev->value, 8, 0);
        }
        else
        {
          eptr = ev->value;

          //24C04 / 08 / 16: the block bits A2..A0 of the device address are address bits 10..8
          if(chip == I2C_CHIP_24C16)
            eptr |= (dev & 7) << 8;

          p = i2c_str(p, "Address -> ", end);
          i2c_hex4(p, (uint32)eptr);
        }
      }
      else if(!rw && two && (bytes == 1))
      {
        eptr |= ev->value;
        p = i2c_str(p, "Addr low -> ", end);
        i2c_hex4(p, (uint32)eptr);
      }
      else
      {
        //A read of a 24C04/08/16 takes the block from the device address only when the pointer is unknown
        p = i2c_str(p, rw ? "Read [" : "Write [", end);

        if(eptr < 0)
          p = i2c_str(p, "?", end);
        else
          p = i2c_hex4(p, (uint32)eptr);

        p = i2c_str(p, "] = ", end);
        i2ct_num(p, ev->value, 8, 0);

        if(eptr >= 0)
          eptr = (eptr + 1) & 0xFFFF;
      }
    }

    bytes++;
  }
}

#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01a8: the chips come from files on the SD card, \i2c_chips\*.txt (one chip per file, the format in README.txt of
//that folder); without the folder (or no valid file) the built-in DS3231M and 24C32/64 descriptions below are used,
//in the same format. The files are read again every time the List opens. Chip = Auto: the chips with AUTO=1 whose
//address range holds the device address, the narrowest range wins; Off: no Info; otherwise the chosen chip only.
//The built-in chips of v1.01a4 .. a7 are kept above (#if 0).
//#define I2CD_MAXCHIPS   24
#define I2CD_MAXCHIPS   48     //v1.01b0
#define I2CD_MAXREGS    64
//#define I2CD_NAME       27
#define I2CD_NAME       57     //v1.01c3: NAME up to 56 characters (the chosen chip is kept by its SHORT name now)
#define DEC_PINS        57     //v1.01c6: PINS= of the chip files (free text up to 56 characters), all three kinds
#define I2CD_RNAME      18
//#define I2CD_EXTRA      64
#define I2CD_EXTRA      96     //v1.01b0: long bit name lists

#define I2CD_HEX        0
#define I2CD_DEC        1
#define I2CD_SDEC       2
#define I2CD_BCD        3
#define I2CD_BIN        4
#define I2CD_BITS       5
#define I2CD_FRAC2      6

//v1.01b0: the tabs of the Chip window (CAT= of the files; tab 0 All)
#define I2C_CAT_TABS    8

static const char *const i2c_cat_names[I2C_CAT_TABS] = { "All", "RTC", "Memory", "Sensors", "Converters", "I/O", "Power", "Display" };

typedef struct
{
  uint16 reg;
  uint8  type;
  uint8  mask;
  char   name[I2CD_RNAME];
  char   extra[I2CD_EXTRA];
} I2CDREG;

typedef struct
{
  char    name[I2CD_NAME];
  char    shortn[8];
  //char    pins[DEC_PINS];         //v1.01c6: PINS= (the probe connections), empty when the file has none
  char    pins[2][DEC_PINS];      //v1.01c7: up to two PINS= lines (e.g. two packages), empty when the file has none
  uint8   lo, hi, autoon, regaddr, blockbits, memory, regsize, autoinc;
  uint8   lo2, hi2, have2;        //v1.01b0: a second address / range (ADDR2)
  uint8   cat;                    //v1.01b0: tab of the Chip window (CAT), 0 = only under All
  uint16  last;
  uint8   nregs;
  I2CDREG data;                   //REGADDR=0: every data byte
  I2CDREG regs[I2CD_MAXREGS];
  char    file[16];               //v1.01d9: its file in \chips\i2c (names edited from the List), empty: built in
} I2CDCHIP;

uint8 scope_i2c_chip = 0;         //0 Auto, 1 Off, 2.. the chips in name order

static I2CDCHIP i2cd[I2CD_MAXCHIPS];
static I2CDCHIP i2cd_tmp;
static uint32   i2cd_n = 0;

#if 0     //v1.01c3: the chosen chip kept by its SHORT name (4 settings words) instead of the NAME (14 words), see below
//v1.01b4: the chosen chip kept by its NAME too (saved in the settings), so it stays the same chip when files are added
//to \i2c_chips\ (the number alone would point to another one); empty: Auto / Off or older settings (the number used)
static char     i2cd_chosen[DEC_CHIPNAME_WORDS * 2];     //at least I2CD_NAME

static void i2c_chip_name_keep(void)
{
  uint32 i;

  for(i = 0; i < sizeof(i2cd_chosen); i++)
    i2cd_chosen[i] = 0;

  if((scope_i2c_chip >= 2) && ((uint32)(scope_i2c_chip - 2) < i2cd_n))
    for(i = 0; (i < (I2CD_NAME - 1)) && i2cd[scope_i2c_chip - 2].name[i]; i++)
      i2cd_chosen[i] = i2cd[scope_i2c_chip - 2].name[i];
}

//The chip of the kept name after the chips are loaded (Auto when it is not there any more)
static void i2c_chip_name_find(void)
{
  uint32 c, i;

  if((scope_i2c_chip < 2) || !i2cd_chosen[0])
    return;

  for(c = 0; c < i2cd_n; c++)
  {
    for(i = 0; (i < (I2CD_NAME - 1)) && i2cd_chosen[i] && (i2cd_chosen[i] == i2cd[c].name[i]); i++);

    if((i2cd_chosen[i] == 0) && (i2cd[c].name[i] == 0))
    {
      scope_i2c_chip = (uint8)(c + 2);
      return;
    }
  }

  scope_i2c_chip = 0;
  i2c_chip_name_keep();
}

//Saved in DEC_CHIPNAME_WORDS settings words, two characters in each
void scope_i2c_chip_name_save(uint16 *p)
{
  uint32 i;

  for(i = 0; i < DEC_CHIPNAME_WORDS; i++)
    p[i] = (uint16)((uint8)i2cd_chosen[i * 2] | ((uint8)i2cd_chosen[(i * 2) + 1] << 8));
}

void scope_i2c_chip_name_load(const uint16 *p)
{
  uint32 i;

  for(i = 0; i < DEC_CHIPNAME_WORDS; i++)
  {
    i2cd_chosen[i * 2]       = (char)(p[i] & 0xFF);
    i2cd_chosen[(i * 2) + 1] = (char)(p[i] >> 8);
  }

  i2cd_chosen[I2CD_NAME - 1] = 0;
}
#endif

//v1.01c3: the chosen chip kept by its SHORT name (up to 7 characters, as the 1-Wire / SPI chips), saved in
//DEC_CHIPNAME_WORDS (4) settings words; empty: Auto / Off. The NAME of older settings does not match a SHORT name
//(except when its first 7 characters are the SHORT name): the choice goes to Auto once.
static char     i2cd_chosen[DEC_CHIPNAME_WORDS * 2];     //SHORT name + 0

static void i2c_chip_name_keep(void)
{
  uint32 i;

  for(i = 0; i < sizeof(i2cd_chosen); i++)
    i2cd_chosen[i] = 0;

  if((scope_i2c_chip >= 2) && ((uint32)(scope_i2c_chip - 2) < i2cd_n))
    for(i = 0; (i < (sizeof(i2cd_chosen) - 1)) && i2cd[scope_i2c_chip - 2].shortn[i]; i++)
      i2cd_chosen[i] = i2cd[scope_i2c_chip - 2].shortn[i];
}

//The chip of the kept SHORT name after the chips are loaded (Auto when it is not there any more)
static void i2c_chip_name_find(void)
{
  uint32 c, i;

  if((scope_i2c_chip < 2) || !i2cd_chosen[0])
    return;

  for(c = 0; c < i2cd_n; c++)
  {
    for(i = 0; (i < (sizeof(i2cd_chosen) - 1)) && i2cd_chosen[i] && (i2cd_chosen[i] == i2cd[c].shortn[i]); i++);

    if((i2cd_chosen[i] == 0) && (i2cd[c].shortn[i] == 0))
    {
      scope_i2c_chip = (uint8)(c + 2);
      return;
    }
  }

  scope_i2c_chip = 0;
  i2c_chip_name_keep();
}

//Saved in DEC_CHIPNAME_WORDS settings words, two characters in each
void scope_i2c_chip_name_save(uint16 *p)
{
  uint32 i;

  for(i = 0; i < DEC_CHIPNAME_WORDS; i++)
    p[i] = (uint16)((uint8)i2cd_chosen[i * 2] | ((uint8)i2cd_chosen[(i * 2) + 1] << 8));
}

void scope_i2c_chip_name_load(const uint16 *p)
{
  uint32 i;

  for(i = 0; i < DEC_CHIPNAME_WORDS; i++)
  {
    i2cd_chosen[i * 2]       = (char)(p[i] & 0xFF);
    i2cd_chosen[(i * 2) + 1] = (char)(p[i] >> 8);
  }

  i2cd_chosen[sizeof(i2cd_chosen) - 1] = 0;
}
static char     i2cd_file[4096];

static const char i2cd_builtin_ds3231[] =
  "NAME=DS3231M RTC\nSHORT=DS3231\nADDR=68\nAUTO=1\nREGADDR=1\nLAST=12\n"
  "REG=00,Seconds,BCD,7F\nREG=01,Minutes,BCD,7F\nREG=02,Hours,BCD,3F\nREG=03,Day,BCD,07\nREG=04,Date,BCD,3F\n"
  "REG=05,Month,BCD,1F\nREG=06,Year,BCD\nREG=07,A1 Seconds,BCD,7F\nREG=08,A1 Minutes,BCD,7F\nREG=09,A1 Hours,BCD,3F\n"
  "REG=0A,A1 Day/Date,BCD,3F\nREG=0B,A2 Minutes,BCD,7F\nREG=0C,A2 Hours,BCD,3F\nREG=0D,A2 Day/Date,BCD,3F\n"
  "REG=0E,Control,BITS,EOSC,BBSQW,CONV,RS2,RS1,INTCN,A2IE,A1IE\nREG=0F,Status,BITS,OSF,-,-,-,EN32k,BSY,A2F,A1F\n"
  "REG=10,Aging,SDEC\nREG=11,Temp MSB,SDEC,C\nREG=12,Temp LSB,FRAC2\n";

static const char i2cd_builtin_24c64[] =
  "NAME=24C32/64 EEPROM\nSHORT=24C64\nADDR=50-57\nAUTO=1\nMEMORY=1\nREGADDR=2\n";

static uint32 i2cd_hexval(const char *s, uint32 *v)
{
  uint32 n = 0, d = 0, c;

  while(*s == ' ')
    s++;

  for(; *s; s++, d++)
  {
    c = (uint8)*s;

    if((c >= '0') && (c <= '9'))      n = (n << 4) | (c - '0');
    else if((c >= 'a') && (c <= 'f')) n = (n << 4) | (c - 'a' + 10);
    else if((c >= 'A') && (c <= 'F')) n = (n << 4) | (c - 'A' + 10);
    else break;
  }

  *v = n;
  return(d);
}

static void i2cd_copy(char *dst, const char *src, uint32 size)
{
  uint32 i = 0;

  while(*src == ' ')
    src++;

  while(src[i] && (i < (size - 1)))
  {
    dst[i] = src[i];
    i++;
  }

  //No trailing blanks
  while(i && (dst[i - 1] == ' '))
    i--;

  dst[i] = 0;
}

static uint32 i2cd_streq(const char *a, const char *b)
{
  while(*a && *b)
  {
    uint8 x = (uint8)*a++, y = (uint8)*b++;

    if((x >= 'a') && (x <= 'z')) x -= 32;
    if((y >= 'a') && (y <= 'z')) y -= 32;

    if(x != y)
      return(0);
  }

  return(*a == *b);
}

static uint8 i2cd_type(const char *t)
{
  if(i2cd_streq(t, "DEC"))   return(I2CD_DEC);
  if(i2cd_streq(t, "SDEC"))  return(I2CD_SDEC);
  if(i2cd_streq(t, "BCD"))   return(I2CD_BCD);
  if(i2cd_streq(t, "BIN"))   return(I2CD_BIN);
  if(i2cd_streq(t, "BITS"))  return(I2CD_BITS);
  if(i2cd_streq(t, "FRAC2")) return(I2CD_FRAC2);
  return(I2CD_HEX);
}

//"name,type,extra..." (the register number already taken off) into a register entry
static void i2cd_regfields(I2CDREG *r, char *v)
{
  char *f[3] = { v, 0, 0 };
  uint32 k = 1, m;

  //The first two commas split name, type and the rest (the extra keeps its commas: bit names)
  for(; *v && (k < 3); v++)
  {
    if(*v == ',')
    {
      *v = 0;
      f[k++] = v + 1;
    }
  }

  i2cd_copy(r->name, f[0], I2CD_RNAME);
  r->type     = f[1] ? i2cd_type(f[1]) : I2CD_HEX;
  r->mask     = 0;
  r->extra[0] = 0;

  if(f[2])
  {
    if((r->type == I2CD_HEX) || (r->type == I2CD_BCD))
    {
      if(i2cd_hexval(f[2], &m))
        r->mask = (uint8)m;
    }
    else
      i2cd_copy(r->extra, f[2], I2CD_EXTRA);
  }
}

//Parse a description (text, \r \n line ends) into i2cd_tmp; 1 when it has a NAME and an address
static uint32 i2cd_parse(char *t)
{
  I2CDCHIP *c = &i2cd_tmp;
  char *line, *eq, *v;
  uint32 x, haveaddr = 0;

  memset(c, 0, sizeof(I2CDCHIP));
  c->regaddr = 1;
  c->regsize = 1;
  c->autoinc = 1;
  c->autoon  = 1;
  c->last    = 0xFF;

  while(*t)
  {
    line = t;

    while(*t && (*t != '\n') && (*t != '\r'))
      t++;

    while((*t == '\n') || (*t == '\r'))
      *t++ = 0;

    while(*line == ' ')
      line++;

    if((*line == '#') || (*line == 0))
      continue;

    for(eq = line; *eq && (*eq != '='); eq++);

    if(!*eq)
      continue;

    *eq = 0;
    v = eq + 1;

    if(i2cd_streq(line, "NAME"))           i2cd_copy(c->name, v, I2CD_NAME);
    else if(i2cd_streq(line, "SHORT"))     i2cd_copy(c->shortn, v, sizeof(c->shortn));
    //else if(i2cd_streq(line, "PINS"))      i2cd_copy(c->pins, v, sizeof(c->pins));     //v1.01c6
    else if(i2cd_streq(line, "PINS"))      { if(!c->pins[1][0]) i2cd_copy(c->pins[c->pins[0][0] ? 1 : 0], v, DEC_PINS); }     //v1.01c7: the first two lines
    else if(i2cd_streq(line, "ADDR"))
    {
      uint32 n = i2cd_hexval(v, &x);

      c->lo = c->hi = (uint8)(x & 0x7F);
      haveaddr = (n > 0);

      while(*v && (*v != '-'))
        v++;

      if((*v == '-') && i2cd_hexval(v + 1, &x))
        c->hi = (uint8)(x & 0x7F);
    }
    else if(i2cd_streq(line, "ADDR2"))
    {
      //v1.01b0: a second address or range
      if(i2cd_hexval(v, &x))
      {
        c->lo2 = c->hi2 = (uint8)(x & 0x7F);
        c->have2 = 1;

        while(*v && (*v != '-'))
          v++;

        if((*v == '-') && i2cd_hexval(v + 1, &x))
          c->hi2 = (uint8)(x & 0x7F);
      }
    }
    else if(i2cd_streq(line, "CAT"))
    {
      //v1.01b0: RTC, Memory, Sensors, Converters, I/O, Power, Display
      uint32 k;

      for(k = 1; k < I2C_CAT_TABS; k++)
        if(i2cd_streq(v, i2c_cat_names[k]))
          c->cat = (uint8)k;
    }
    else if(i2cd_streq(line, "AUTO"))      { i2cd_hexval(v, &x); c->autoon = (x != 0); }
    else if(i2cd_streq(line, "REGADDR"))   { i2cd_hexval(v, &x); c->regaddr = (uint8)((x > 2) ? 2 : x); }
    else if(i2cd_streq(line, "BLOCKBITS")) { i2cd_hexval(v, &x); c->blockbits = (uint8)((x > 3) ? 3 : x); }
    else if(i2cd_streq(line, "MEMORY"))    { i2cd_hexval(v, &x); c->memory = (x != 0); }
    else if(i2cd_streq(line, "REGSIZE"))   { i2cd_hexval(v, &x); c->regsize = (x == 2) ? 2 : 1; }
    else if(i2cd_streq(line, "AUTOINC"))   { i2cd_hexval(v, &x); c->autoinc = (x != 0); }
    else if(i2cd_streq(line, "LAST"))      { i2cd_hexval(v, &x); c->last = (uint16)x; }
    else if(i2cd_streq(line, "DATA"))      i2cd_regfields(&c->data, v);
    else if(i2cd_streq(line, "REG") && (c->nregs < I2CD_MAXREGS))
    {
      char *q = v;

      if(!i2cd_hexval(v, &x))
        continue;

      while(*q && (*q != ','))
        q++;

      if(!*q)
        continue;

      c->regs[c->nregs].reg = (uint16)x;
      i2cd_regfields(&c->regs[c->nregs], q + 1);
      c->nregs++;
    }
  }

  if(!c->shortn[0])
    i2cd_copy(c->shortn, c->name, sizeof(c->shortn));

  if(c->hi < c->lo)
    c->hi = c->lo;

  if(c->hi2 < c->lo2)
    c->hi2 = c->lo2;

  return(c->name[0] && haveaddr);
}

//i2cd_tmp into the list, kept in name order
static void i2cd_insert(void)
{
  uint32 i, k;

  if(i2cd_n >= I2CD_MAXCHIPS)
    return;

  for(i = 0; i < i2cd_n; i++)
  {
    const char *a = i2cd_tmp.name, *b = i2cd[i].name;

    for(k = 0; a[k] && (a[k] == b[k]); k++);

    if((uint8)a[k] < (uint8)b[k])
      break;
  }

  for(k = i2cd_n; k > i; k--)
    memcpy(&i2cd[k], &i2cd[k - 1], sizeof(I2CDCHIP));

  memcpy(&i2cd[i], &i2cd_tmp, sizeof(I2CDCHIP));
  i2cd_n++;
}

static void i2cd_builtin(const char *t)
{
  uint32 i;

  for(i = 0; t[i] && (i < (sizeof(i2cd_file) - 1)); i++)
    i2cd_file[i] = t[i];

  i2cd_file[i] = 0;

  if(i2cd_parse(i2cd_file))
    i2cd_insert();
}

void scope_i2c_load_chips(void)
{
  DIR     dir;
  FILINFO fno;
  FIL     fp;
  UINT    br;
  char    path[48];
  uint32  i, k, len;

  i2cd_n = 0;

  //if(f_opendir(&dir, "\\i2c_chips") == FR_OK)
  if(f_opendir(&dir, "\\chips\\i2c") == FR_OK)     //v1.01c2: all chip folders in chips
  {
    while((f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
    {
      if(fno.fattrib & AM_DIR)
        continue;

      for(len = 0; fno.fname[len]; len++);

      //*.txt
      if((len < 5) || !i2cd_streq(&fno.fname[len - 4], ".txt") || (len > 30))
        continue;

      k = 0;
      //for(i = 0; "\\i2c_chips\\"[i]; i++) path[k++] = "\\i2c_chips\\"[i];
      for(i = 0; "\\chips\\i2c\\"[i]; i++) path[k++] = "\\chips\\i2c\\"[i];     //v1.01c2
      for(i = 0; i < len; i++) path[k++] = fno.fname[i];
      path[k] = 0;

      if(f_open(&fp, path, FA_READ) != FR_OK)
        continue;

      br = 0;

      if(f_read(&fp, i2cd_file, sizeof(i2cd_file) - 1, &br) != FR_OK)
        br = 0;

      f_close(&fp);
      i2cd_file[br] = 0;

      if(br && i2cd_parse(i2cd_file))
      {
        i2cd_copy(i2cd_tmp.file, fno.fname, sizeof(i2cd_tmp.file));     //v1.01d9
        i2cd_insert();
      }
    }

    f_closedir(&dir);
  }

  if(!i2cd_n)
  {
    i2cd_builtin(i2cd_builtin_ds3231);
    i2cd_builtin(i2cd_builtin_24c64);
  }

  i2c_chip_name_find();     //v1.01b4

  if(scope_i2c_chip >= (i2cd_n + 2))
    scope_i2c_chip = 0;
}

//v1.01b0: the chip answers to dev (ADDR or ADDR2); *w the width of the range that holds it
static uint32 i2cd_has(const I2CDCHIP *c, uint32 dev, uint32 *w)
{
  if((dev >= c->lo) && (dev <= c->hi))
  {
    *w = c->hi - c->lo;
    return(1);
  }

  if(c->have2 && (dev >= c->lo2) && (dev <= c->hi2))
  {
    *w = c->hi2 - c->lo2;
    return(1);
  }

  return(0);
}

//The chip of a device address: its index, -1 none
static int32 i2cd_for(uint32 dev)
{
  int32  best = -1;
  uint32 i, w, bw = 0x100;

  if(scope_i2c_chip == 1)
    return(-1);

  if(scope_i2c_chip >= 2)
  {
    i = scope_i2c_chip - 2;
    return(((i < i2cd_n) && i2cd_has(&i2cd[i], dev, &w)) ? (int32)i : -1);
  }

  for(i = 0; i < i2cd_n; i++)
  {
    if(!i2cd[i].autoon || !i2cd_has(&i2cd[i], dev, &w))
      continue;

    if(w < bw)
    {
      bw = w;
      best = (int32)i;
    }
  }

  return(best);
}

#if 0     //v1.01b0: the window with tabs counts its own rows (i2cc_filter)
//Choices of the Chip button: 0 Auto, 1 Off, then the chips
static uint32 i2c_nchoices(void)
{
  return(i2cd_n + 2);
}
#endif

static void i2c_choice_name(uint32 r, char *buf, uint32 size)
{
  char *p = buf, *end = buf + size - 1;

  if(r == 0)      { i2c_str(p, "Auto (by address)", end); return; }
  if(r == 1)      { i2c_str(p, "Off", end); return; }
  if((r - 2) >= i2cd_n) { *p = 0; return; }

  p = i2c_str(p, i2cd[r - 2].name, end);
  p = i2c_str(p, "  (0x", end);
  if(p < (end - 2)) { i2c_hex2(p, i2cd[r - 2].lo); p += 2; *p = 0; }

  if(i2cd[r - 2].hi != i2cd[r - 2].lo)
  {
    p = i2c_str(p, "..", end);
    if(p < (end - 2)) { i2c_hex2(p, i2cd[r - 2].hi); p += 2; *p = 0; }
  }

  //v1.01b0: the second address / range
  if(i2cd[r - 2].have2)
  {
    p = i2c_str(p, ", 0x", end);
    if(p < (end - 2)) { i2c_hex2(p, i2cd[r - 2].lo2); p += 2; *p = 0; }

    if(i2cd[r - 2].hi2 != i2cd[r - 2].lo2)
    {
      p = i2c_str(p, "..", end);
      if(p < (end - 2)) { i2c_hex2(p, i2cd[r - 2].hi2); p += 2; *p = 0; }
    }
  }

  i2c_str(p, ")", end);
}

static const char *i2c_choice_short(void)
{
  if(scope_i2c_chip == 0) return("Auto");
  if(scope_i2c_chip == 1) return("Off");
  if((uint32)(scope_i2c_chip - 2) < i2cd_n) return(i2cd[scope_i2c_chip - 2].shortn);
  return("Auto");
}

static char *i2c_hex4(char *p, uint32 v)
{
  *p++ = '0'; *p++ = 'x';
  *p++ = i2c_hexd[(v >> 12) & 15];
  *p++ = i2c_hexd[(v >> 8) & 15];
  *p++ = i2c_hexd[(v >> 4) & 15];
  *p++ = i2c_hexd[v & 15];
  *p = 0;
  return(p);
}

//A value as its register type says (bits = 8 or 16)
static char *i2cd_value(char *p, char *end, const I2CDREG *r, uint32 v, uint32 bits)
{
  char  t[24];
  int32 sv;
  uint32 b, k;

  switch(r ? r->type : I2CD_HEX)
  {
    case I2CD_DEC:
      scope_print_decimal(t, (int32)v, 0, 0);
      p = i2c_str(p, t, end);
      break;

    case I2CD_SDEC:
      sv = (bits > 8) ? (int32)(int16)v : (int32)(signed char)v;
      scope_print_decimal(t, (sv < 0) ? -sv : sv, 0, (sv < 0) ? 1 : 0);
      p = i2c_str(p, t, end);
      break;

    case I2CD_BCD:
      if(r->mask) v &= r->mask;
      t[0] = '0' + ((v >> 4) & 15);
      t[1] = '0' + (v & 15);
      t[2] = 0;
      p = i2c_str(p, t, end);
      break;

    case I2CD_BIN:
      for(b = bits, k = 0; b-- > 0; )
        t[k++] = ((v >> b) & 1) ? '1' : '0';
      t[k] = 0;
      p = i2c_str(p, t, end);
      break;

    case I2CD_BITS:
    {
      //Names of bit 7 .. bit 0 in the extra, comma separated; the set bits listed
      const char *e = r->extra;
      uint32 any = 0;

      for(b = 8; b-- > 0; )
      {
        char nm[16];

        for(k = 0; *e && (*e != ',') && (k < 15); e++)
          nm[k++] = *e;

        nm[k] = 0;

        while(*e && (*e != ','))
          e++;

        if(*e == ',')
          e++;

        if(((v >> b) & 1) && nm[0] && !((nm[0] == '-') && !nm[1]))
        {
          if(any) p = i2c_str(p, " ", end);
          p = i2c_str(p, nm, end);
          any = 1;
        }
      }

      if(!any)
        p = i2c_str(p, "-", end);

      return(p);
    }

    case I2CD_FRAC2:
      p = i2c_str(p, (const char *[]){ ".00", ".25", ".50", ".75" }[(v >> 6) & 3], end);
      break;

    default:
      if(r && r->mask) v &= r->mask;
      if(bits > 8) i2c_hex4(t, v);
      else { t[0] = '0'; t[1] = 'x'; i2c_hex2(&t[2], (uint8)v); t[4] = 0; }
      p = i2c_str(p, t, end);
      break;
  }

  //A unit after DEC / SDEC
  if(r && ((r->type == I2CD_DEC) || (r->type == I2CD_SDEC)) && r->extra[0])
  {
    p = i2c_str(p, " ", end);
    p = i2c_str(p, r->extra, end);
  }

  return(p);
}

static const I2CDREG *i2cd_reg(const I2CDCHIP *c, uint32 reg)
{
  uint32 i;

  for(i = 0; i < c->nregs; i++)
    if(c->regs[i].reg == reg)
      return(&c->regs[i]);

  return(0);
}

//"name" of a register, or "Reg 0x3F"
static char *i2cd_regname(char *p, char *end, const I2CDCHIP *c, uint32 reg)
{
  const I2CDREG *r = i2cd_reg(c, reg);
  char t[8];

  if(r && r->name[0])
    return(i2c_str(p, r->name, end));

  p = i2c_str(p, "Reg ", end);
  t[0] = '0'; t[1] = 'x';
  i2c_hex2(&t[2], (uint8)reg);
  t[4] = 0;
  return(i2c_str(p, t, end));
}

//The Info column for all rows
static void i2ct_annotate(void)
{
  static int32 ptr[I2CD_MAXCHIPS];
  static uint8 hib[I2CD_MAXCHIPS], half[I2CD_MAXCHIPS];
  uint32 e, bytes = 0, dev = 0, rw = 0;
  int32  c = -1;
  char  *p, *end;
  I2CDCHIP *ch;
  I2CEVENT *ev;

  for(e = 0; e < I2CD_MAXCHIPS; e++)
  {
    ptr[e]  = -1;
    half[e] = 0;
  }

  for(e = 0; e < i2c_nev; e++)
  {
    ev  = &i2c_ev[e];
    p   = i2ct_info[e];
    end = &i2ct_info[e][I2C_INFO_LEN - 1];
    *p  = 0;

    if(ev->type != I2C_EV_BYTE)
      continue;

    if(ev->addr == 1)
    {
      dev   = ev->value >> 1;
      rw    = ev->value & 1;
      bytes = 0;
      c     = i2cd_for(dev);

      if(c >= 0)
      {
        i2c_str(p, i2cd[c].name, end);
        half[c] = 0;
      }

      continue;
    }

    if((c < 0) || (ev->addr == 2))
      continue;

    ch = &i2cd[c];

    if(ch->regaddr == 0)
    {
      //No registers: every byte is the chip's data
      p = i2c_str(p, ch->data.name[0] ? ch->data.name : "Data", end);
      p = i2c_str(p, " = ", end);
      i2cd_value(p, end, &ch->data, ev->value, 8);
    }
    else if(!rw && (bytes < ch->regaddr))
    {
      //The register / memory address the master writes first
      if((ch->regaddr == 2) && (bytes == 0))
      {
        ptr[c] = ev->value << 8;
        p = i2c_str(p, "Addr high ", end);
        i2cd_value(p, end, 0, ev->value, 8);
      }
      else
      {
        ptr[c] = (ch->regaddr == 2) ? ((ptr[c] & 0xFF00) | ev->value) : ev->value;

        if(ch->blockbits)
          ptr[c] |= (dev & ((1 << ch->blockbits) - 1)) << 8;

        half[c] = 0;

        if(ch->memory)
        {
          p = i2c_str(p, "Address -> ", end);
          i2c_hex4(p, (uint32)ptr[c]);
        }
        else
        {
          p = i2c_str(p, "Reg -> ", end);
          i2cd_regname(p, end, ch, (uint32)ptr[c]);
        }
      }
    }
    else if(ptr[c] < 0)
      i2c_str(p, ch->memory ? (rw ? "Read [?]" : "Write [?]") : "? (register unknown)", end);
    else if(ch->memory)
    {
      p = i2c_str(p, rw ? "Read [" : "Write [", end);
      p = i2c_hex4(p, (uint32)ptr[c]);
      p = i2c_str(p, "] = ", end);
      i2cd_value(p, end, 0, ev->value, 8);
      ptr[c] = (ptr[c] + 1) & 0xFFFF;
    }
    else
    {
      const I2CDREG *r = i2cd_reg(ch, (uint32)ptr[c]);
      uint32 next = 1;

      if(ch->regsize == 2)
      {
        if(!half[c])
        {
          //The high byte; the value comes with the low one
          hib[c]  = ev->value;
          half[c] = 1;
          next    = 0;
          p = i2cd_regname(p, end, ch, (uint32)ptr[c]);
          p = i2c_str(p, " hi", end);
        }
        else
        {
          half[c] = 0;
          p = i2cd_regname(p, end, ch, (uint32)ptr[c]);
          p = i2c_str(p, " = ", end);
          i2cd_value(p, end, r, ((uint32)hib[c] << 8) | ev->value, 16);
        }
      }
      else
      {
        p = i2cd_regname(p, end, ch, (uint32)ptr[c]);
        p = i2c_str(p, " = ", end);
        i2cd_value(p, end, r, ev->value, 8);
      }

      if(next && ch->autoinc)
        ptr[c] = (ptr[c] >= ch->last) ? 0 : (ptr[c] + 1);
    }

    bytes++;
  }
}

#if 0     //v1.01b0: replaced by the window with tabs below
//v1.01a7: the chip choice: a window with one row per chip, moved with the finger, a tap on a row takes it, Close
//(or a tap outside) leaves the choice as it is
#define I2CC_X        150
#define I2CC_Y        50
#define I2CC_W        500
#define I2CC_H        410
#define I2CC_ROW_H    44
#define I2CC_ROWS     7
#define I2CC_Y0       (I2CC_Y + 50)

static void i2cc_draw(int32 top)
{
  int32 r, y;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(I2CC_X, I2CC_Y, I2CC_W, I2CC_H);
  display_set_fg_color(0x0040C040);
  display_draw_rect(I2CC_X, I2CC_Y, I2CC_W, I2CC_H);

  display_set_font(&font_3);
  display_set_fg_color(0x0060E060);
  display_text(I2CC_X + 12, I2CC_Y + 14, "Chip for the Info column");

  display_set_fg_color(MIDLEGREY_COLOR);
  display_fill_rounded_rect(I2CC_X + I2CC_W - 90, I2CC_Y + 6, 80, 36, 3);
  display_set_fg_color(WHITE_COLOR);
  display_text(I2CC_X + I2CC_W - 78, I2CC_Y + 15, "Close");

  for(r = 0; (r < I2CC_ROWS) && ((uint32)(top + r) < i2c_nchoices()); r++)
  {
    char nm[48];

    y = I2CC_Y0 + (r * I2CC_ROW_H);

    display_set_fg_color(((top + r) == scope_i2c_chip) ? 0x0040C040 : (((top + r) & 1) ? 0x00303030 : 0x00262626));
    display_fill_rounded_rect(I2CC_X + 8, y, I2CC_W - 16, I2CC_ROW_H - 4, 3);
    display_set_fg_color(((top + r) == scope_i2c_chip) ? BLACK_COLOR : WHITE_COLOR);
    i2c_choice_name((uint32)(top + r), nm, sizeof(nm));
    //display_text(I2CC_X + 20, y + 12, (int8 *)nm);
    //v1.01a9: the chips numbered (1 ..) in front of the name, Auto / Off without a number
    if((top + r) >= 2)
    {
      char num[8];

      i2c_str(scope_print_decimal(num, top + r - 1, 0, 0), ".", num + 7);
      display_text(I2CC_X + 20, y + 12, (int8 *)num);
    }

    display_text(I2CC_X + 56, y + 12, (int8 *)nm);
  }

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(I2CC_X, I2CC_Y, I2CC_W + 1, I2CC_H + 1);
}

static void i2c_chip_pick(void)
{
  int32 n = (int32)i2c_nchoices(), top = 0, maxtop = (n > I2CC_ROWS) ? (n - I2CC_ROWS) : 0, x0, y0, top0, nt, moved, r;

  tp_i2c_wait_for_touch_release();
  i2cc_draw(top);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x0 = xtouch;
    y0 = ytouch;

    //Outside or Close
    if((x0 < I2CC_X) || (x0 > (I2CC_X + I2CC_W)) || (y0 < I2CC_Y) || (y0 > (I2CC_Y + I2CC_H)) ||
       ((x0 >= (I2CC_X + I2CC_W - 90)) && (y0 <= (I2CC_Y + 44))))
    {
      tp_i2c_wait_for_touch_release();
      return;
    }

    //Drag moves the rows, a tap without moving takes a row
    top0  = top;
    moved = 0;

    while(havetouch)
    {
      if((((int32)ytouch - y0) > 8) || ((y0 - (int32)ytouch) > 8))
        moved = 1;

      nt = top0 + ((y0 - (int32)ytouch) / I2CC_ROW_H);

      if(nt < 0)      nt = 0;
      if(nt > maxtop) nt = maxtop;

      if(nt != top)
      {
        top = nt;
        i2cc_draw(top);
      }

      tp_i2c_read_status();
    }

    if(!moved && (y0 >= I2CC_Y0))
    {
      r = top + ((y0 - I2CC_Y0) / I2CC_ROW_H);

      if((r >= 0) && (r < n) && ((y0 - I2CC_Y0) < (I2CC_ROWS * I2CC_ROW_H)))
      {
        scope_i2c_chip = (uint8)r;
        i2c_chip_name_keep();     //v1.01b4
        i2cc_draw(top);
        return;
      }
    }
  }
}
#endif

//v1.01b0: the chip choice with tabs on top (All, RTC, Memory, Sensors, Converters, I/O, Power, Display: CAT= of the
//files) that show only the chips of that kind; Auto and Off are always the first two rows. The rows move with the
//finger, a tap on a row takes it, Close (or a tap outside) leaves the choice. Numbers as in All. The window of v1.01a7
//(no tabs) above.
#define I2CC2_X       20
#define I2CC2_Y       40
#define I2CC2_W       760
#define I2CC2_H       432
#define I2CC2_TAB_Y   (I2CC2_Y + 46)
#define I2CC2_TAB_W   92
#define I2CC3_TAB_W   82      //v1.01b5: 8 tabs and Close in one row
#define I2CC2_ROW_H   44
#define I2CC2_Y0      (I2CC2_Y + 92)
#define I2CC2_ROWS    7

static uint8  i2cc_tab = 0;
static uint8  i2cc_list[I2CD_MAXCHIPS + 2];
static uint32 i2cc_n = 0;

//The choices of the tab: Auto, Off, then the chips of that kind
static void i2cc_filter(void)
{
  uint32 i;

  i2cc_n = 0;
  i2cc_list[i2cc_n++] = 0;
  i2cc_list[i2cc_n++] = 1;

  for(i = 0; i < i2cd_n; i++)
    if((i2cc_tab == 0) || (i2cd[i].cat == i2cc_tab))
      i2cc_list[i2cc_n++] = (uint8)(i + 2);
}

static void i2cc2_draw(int32 top)
{
  int32 r, y, t;
  uint32 c;
  //char  nm[56], num[8];
  char  nm[84], num[8];     //v1.01c3: NAME up to 56 characters and the addresses

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(I2CC2_X, I2CC2_Y, I2CC2_W, I2CC2_H);
  display_set_fg_color(0x0040C040);
  display_draw_rect(I2CC2_X, I2CC2_Y, I2CC2_W, I2CC2_H);

  display_set_font(&font_3);
  display_set_fg_color(0x0060E060);
  display_text(I2CC2_X + 12, I2CC2_Y + 12, "Chip for the Info column");

  //display_set_fg_color(MIDLEGREY_COLOR);
  //display_fill_rounded_rect(I2CC2_X + I2CC2_W - 90, I2CC2_Y + 4, 80, 36, 3);
  //display_set_fg_color(WHITE_COLOR);
  //display_text(I2CC2_X + I2CC2_W - 78, I2CC2_Y + 13, "Close");

  //Tabs
  //v1.01b5: narrower (82 apart), the texts centred, Close as the last one of the row in red with a light edge
  for(t = 0; t < I2C_CAT_TABS; t++)
  {
    int32 x = I2CC2_X + 8 + (t * I2CC3_TAB_W);

    display_set_fg_color((t == i2cc_tab) ? ORANGE_COLOR : MIDLEGREY_COLOR);
    display_fill_rounded_rect(x, I2CC2_TAB_Y, I2CC3_TAB_W - 4, 36, 3);
    display_set_fg_color((t == i2cc_tab) ? BLACK_COLOR : WHITE_COLOR);
    display_text(x + ((I2CC3_TAB_W - 4 - (int32)scope_text_width(i2c_cat_names[t])) / 2), I2CC2_TAB_Y + 10, (int8 *)i2c_cat_names[t]);
  }

  {
    int32 x = I2CC2_X + 8 + (I2C_CAT_TABS * I2CC3_TAB_W);

    display_set_fg_color(0x00A03030);
    display_fill_rounded_rect(x, I2CC2_TAB_Y, I2CC3_TAB_W - 4, 36, 3);
    display_set_fg_color(0x00E08080);
    display_draw_rounded_rect(x, I2CC2_TAB_Y, I2CC3_TAB_W - 4, 36, 3);
    display_set_fg_color(WHITE_COLOR);
    display_text(x + ((I2CC3_TAB_W - 4 - (int32)scope_text_width("Close")) / 2), I2CC2_TAB_Y + 10, "Close");
  }

  for(r = 0; (r < I2CC2_ROWS) && ((uint32)(top + r) < i2cc_n); r++)
  {
    c = i2cc_list[top + r];
    y = I2CC2_Y0 + (r * I2CC2_ROW_H);

    display_set_fg_color((c == scope_i2c_chip) ? 0x0040C040 : ((r & 1) ? 0x00303030 : 0x00262626));
    display_fill_rounded_rect(I2CC2_X + 8, y, I2CC2_W - 16, I2CC2_ROW_H - 4, 3);
    display_set_fg_color((c == scope_i2c_chip) ? BLACK_COLOR : WHITE_COLOR);

    //The number of the chip (as in All), Auto / Off without
    if(c >= 2)
    {
      i2c_str(scope_print_decimal(num, c - 1, 0, 0), ".", num + 7);
      display_text(I2CC2_X + 20, y + 12, (int8 *)num);
    }

    i2c_choice_name(c, nm, sizeof(nm));
    display_text(I2CC2_X + 60, y + 12, (int8 *)nm);
  }

  if(i2cc_n <= 2)
  {
    display_set_fg_color(LIGHTGREY1_COLOR);
    display_text(I2CC2_X + 20, I2CC2_Y0 + (2 * I2CC2_ROW_H) + 12, "No chip of this kind in \\chips\\i2c\\");
  }

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(I2CC2_X, I2CC2_Y, I2CC2_W + 1, I2CC2_H + 1);
}

static void i2c_chip_pick(void)
{
  int32 top = 0, maxtop, x0, y0, top0, nt, moved, r;

  tp_i2c_wait_for_touch_release();

  i2cc_filter();
  maxtop = ((int32)i2cc_n > I2CC2_ROWS) ? ((int32)i2cc_n - I2CC2_ROWS) : 0;
  i2cc2_draw(top);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x0 = xtouch;
    y0 = ytouch;

    //Outside or Close
    //v1.01b5: Close in the row of the tabs
    if((x0 < I2CC2_X) || (x0 > (I2CC2_X + I2CC2_W)) || (y0 < I2CC2_Y) || (y0 > (I2CC2_Y + I2CC2_H)) ||
       ((y0 >= I2CC2_TAB_Y) && (y0 < (I2CC2_TAB_Y + 36)) && (x0 >= (I2CC2_X + 8 + (I2C_CAT_TABS * I2CC3_TAB_W)))))
    {
      tp_i2c_wait_for_touch_release();
      return;
    }

    //A tab
    if((y0 >= I2CC2_TAB_Y) && (y0 < (I2CC2_TAB_Y + 36)) && (x0 >= (I2CC2_X + 8)))
    {
      r = (x0 - (I2CC2_X + 8)) / I2CC3_TAB_W;

      if((r >= 0) && (r < I2C_CAT_TABS))
      {
        i2cc_tab = (uint8)r;
        i2cc_filter();
        top    = 0;
        maxtop = ((int32)i2cc_n > I2CC2_ROWS) ? ((int32)i2cc_n - I2CC2_ROWS) : 0;
        i2cc2_draw(top);
      }

      tp_i2c_wait_for_touch_release();
      continue;
    }

    //Drag moves the rows, a tap without moving takes a row
    top0  = top;
    moved = 0;

    while(havetouch)
    {
      if((((int32)ytouch - y0) > 8) || ((y0 - (int32)ytouch) > 8))
        moved = 1;

      nt = top0 + ((y0 - (int32)ytouch) / I2CC2_ROW_H);

      if(nt < 0)      nt = 0;
      if(nt > maxtop) nt = maxtop;

      if(nt != top)
      {
        top = nt;
        i2cc2_draw(top);
      }

      tp_i2c_read_status();
    }

    if(!moved && (y0 >= I2CC2_Y0) && ((y0 - I2CC2_Y0) < (I2CC2_ROWS * I2CC2_ROW_H)))
    {
      r = top + ((y0 - I2CC2_Y0) / I2CC2_ROW_H);

      if((r >= 0) && ((uint32)r < i2cc_n))
      {
        scope_i2c_chip = i2cc_list[r];
        i2c_chip_name_keep();     //v1.01b4
        i2cc2_draw(top);
        return;
      }
    }
  }
}

//v1.01b2: the Info column of 1-Wire: the ROM command after a RESET, the 8 bytes of a ROM code (Read / Match ROM:
//family, serial, CRC), the function command after it (DS18B20 names) and its bytes; Search ROM bits are not decoded
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01c2: the chips of 1-Wire (\ow_chips\) and SPI (\spi_chips\) from the SD card, one parser for both. A file:
//  NAME=DS18B20 Thermometer      SHORT=DS18B20 (7 characters)     FAMILY=28 (1-Wire family code, for Auto)
//  FRAME=1 (SPI: no command byte, the bytes by their place in the frame)     ORDER=LE / BE (bytes of a value; 1-Wire LE,
//  SPI BE by default)
//  CMD=code,name[,address bytes[,dummy bytes]]       (SPI: the address bytes after the command; 1-Wire: none)
//  DATA=cmd,offset,length,name,type[,...]            cmd: the command (hex) or * (FRAME=1 / any); offset: the byte after
//       the command (and its address / dummy bytes) where the value starts, length 1..4 bytes;
//       type HEX, DEC, BIN: the value; U / S: unsigned / signed number, then scale,unit,shift,mask (all optional:
//       S,0.0625,C = signed x 0.0625 C; U,0.25,C,3,FFF = >> 3, & 0xFFF, x 0.25); BITS: then the names of bit 7 .. 0
//The Info column shows the command, "Addr = 0x001000", and on the last byte of a value "name = value unit".
#define XC_MAXCHIPS     40
#define XC_MAXCMDS      40
//#define XC_MAXDATA      24
#define XC_MAXDATA      40     //v1.01d2: the LIN files have many signals (AR6000 version A: 34)
#define XC_OW           0
#define XC_SPI          1
#define XC_CAN          2     //v1.01c8: \chips\can
//#define XC_KINDS        3
#define XC_DMX          3     //v1.01c9: \chips\dmx (fixtures: START=, CH=)
//#define XC_KINDS        4
#define XC_LIN          4     //v1.01d2: \chips\lin (ID= frames, DATA= signals, bits by shift / mask)
#define XC_KINDS        5
#define XC_CMD_CAN      (-2)  //v1.01c8: xc_data_info for a CAN frame (the ID in can_ann_id, conditions checked)

typedef struct
{
  uint8  code, naddr, ndummy;
  char   name[I2CD_RNAME];
  uint32 id;                      //v1.01c8: CAN: ID= (bit 31 set: an extended 29 bit ID)
} XCCMD;

typedef struct
{
  int16   cmd;                    //-1 any
  uint8   off, len, num, sign, shift, dec;
  uint32  mask;
  double  scale;
  I2CDREG r;                      //name, type (HEX / DEC / BIN / BITS), extra (bit names / unit)
  uint32  cid;                    //v1.01c8: CAN: the ID of the DATA line (cmd -1: any)
  uint8   cond, coff, cval;       //v1.01c8: CAN: only when the byte at coff is cval (DATA=7E8:2=0C,...)
  uint8   cmask;                  //v1.01d2: the bits of the condition byte compared (DATA=16:2=01&07,...; FF when none)
  uint8   list;                   //v1.01d2: type LIST: the value names in r.extra, '/' separated (value 0 first)
  double  offs;                   //v1.01d2: U / S: added after the scale (U,0.1,V,0,3F,10.6 = 10.6 + 0.1 x value)
} XCDATA;

#define XC_NAME         57     //v1.01c3: NAME up to 56 characters (was I2CD_NAME 27)

typedef struct
{
  //char   name[I2CD_NAME];
  char   name[XC_NAME];           //v1.01c3
  char   shortn[8];
  char   cat[12];                 //v1.01d7: CAT= the tab of the chip window (LIN), empty: "Other"
  char   file[16];                //v1.01d9: its file name (names edited from the List)
  //char   pins[DEC_PINS];          //v1.01c6: PINS= (the probe connections), empty when the file has none
  char   pins[2][DEC_PINS];       //v1.01c7: up to two PINS= lines (e.g. two packages), empty when the file has none
  int16  family;                  //-1 none
  uint16 start;                   //v1.01c9: DMX: START= the start address of the fixture (decimal, 1 when none)
  uint8  frame, be, ncmd, ndata;
  XCCMD  cmd[XC_MAXCMDS];
  XCDATA data[XC_MAXDATA];
} XCCHIP;

static XCCHIP xc[XC_MAXCHIPS];
static XCCHIP xc_tmp;
static uint32 xc_n = 0;
static int32  xc_loaded = -1;              //the kind loaded (XC_OW / XC_SPI), -1 none
uint8  scope_ow_chip  = 0;                 //0 Auto (by the family code), 1 Off, 2.. the chips
uint8  scope_spi_chip = 0;                 //0 Off, 1.. the chips
//static char xc_chosen[2][8];               //the chosen chips by their SHORT name (saved in the settings)
static char xc_chosen[XC_KINDS][8];        //the chosen chips by their SHORT name (saved in the settings; v1.01c8: + CAN)
uint8  scope_can_chip = 0;                 //v1.01c8: 0 Off, 1.. the files of \chips\can
uint8  scope_dmx_chip = 0;                 //v1.01c9: 0 Off, 1.. the fixtures of \chips\dmx (not saved: no room in the settings)
uint8  scope_lin_chip = 0;                 //v1.01d2: 0 Off, 1.. the files of \chips\lin
static uint32 can_ann_id = 0;              //v1.01c8: the ID of the frame xc_data_info decodes (bit 31 extended)

//A number with a dot ("0.0625"): its value and the digits after the dot
static double xc_double(const char *s, uint8 *dec)
{
  double v = 0.0, f = 0.1;
  uint32 neg = 0, d = 0;

  while(*s == ' ')
    s++;

  if(*s == '-')
  {
    neg = 1;
    s++;
  }

  for(; (*s >= '0') && (*s <= '9'); s++)
    v = (v * 10.0) + (*s - '0');

  if(*s == '.')
    for(s++; (*s >= '0') && (*s <= '9'); s++, f *= 0.1, d++)
      v += (*s - '0') * f;

  *dec = (uint8)((d > 4) ? 4 : d);
  return(neg ? -v : v);
}

//The comma separated fields of v (at most n), the rest of the line in the last one
static uint32 xc_fields(char *v, char **f, uint32 n)
{
  uint32 k = 0;

  f[k++] = v;

  for(; *v && (k < n); v++)
  {
    if(*v == ',')
    {
      *v = 0;
      f[k++] = v + 1;
    }
  }

  return(k);
}

static void xc_data(XCCHIP *c, char *v)
{
  XCDATA *d;
  //char   *f[6] = { 0, 0, 0, 0, 0, 0 }, *g[4];
  char   *f[6] = { 0, 0, 0, 0, 0, 0 }, *g[5];     //v1.01d2: + the offset of U / S
  uint32  n, x, k;

  if(c->ndata >= XC_MAXDATA)
    return;

  //cmd, offset, length, name, type, rest
  if(xc_fields(v, f, 6) < 5)
    return;

  d = &c->data[c->ndata];
  memset(d, 0, sizeof(XCDATA));

  if(f[0][0] == '*')
    d->cmd = -1;
  else if(i2cd_hexval(f[0], &x))
  {
    d->cmd = (int16)x;
    d->cid = x;     //v1.01c8: the whole CAN ID

    //v1.01c8: CAN: id:offset=value, the line only when that byte of the frame has the value (e.g. 7E8:2=0C)
    {
      char  *s = f[0];
      uint32 o, cv;

      while(*s && (*s != ':'))
        s++;

      if((*s == ':') && i2cd_hexval(s + 1, &o))
      {
        while(*s && (*s != '='))
          s++;

        if((*s == '=') && i2cd_hexval(s + 1, &cv))
        {
          d->cond  = 1;
          d->coff  = (uint8)o;
          d->cval  = (uint8)cv;
          d->cmask = 0xFF;

          //v1.01d2: &mask: only these bits of the byte (e.g. 16:2=01&07)
          while(*s && (*s != '&'))
            s++;

          if((*s == '&') && i2cd_hexval(s + 1, &cv))
          {
            d->cmask = (uint8)cv;
            d->cval &= d->cmask;
          }
        }
      }
    }
  }
  else
    return;

  i2cd_hexval(f[1], &x);  d->off = (uint8)x;
  i2cd_hexval(f[2], &x);  d->len = (uint8)((x < 1) ? 1 : (x > 4) ? 4 : x);
  i2cd_copy(d->r.name, f[3], I2CD_RNAME);

  if(i2cd_streq(f[4], "U") || i2cd_streq(f[4], "S"))
  {
    d->num   = 1;
    d->sign  = i2cd_streq(f[4], "S");
    d->scale = 1.0;
    d->r.type = I2CD_DEC;

    //scale, unit, shift, mask (v1.01d2: , offset)
    if(f[5])
    {
      for(k = 0; k < 5; k++)
        g[k] = 0;

      n = xc_fields(f[5], g, 5);

      for(k = n; k < 5; k++)
        g[k] = (char *)"";

      if(g[0][0])
        d->scale = xc_double(g[0], &d->dec);

      i2cd_copy(d->r.extra, g[1], I2CD_EXTRA);

      if(i2cd_hexval(g[2], &x)) d->shift = (uint8)((x > 31) ? 31 : x);
      if(i2cd_hexval(g[3], &x)) d->mask  = x;

      //v1.01d2: the offset (decimal, with a dot), its digits after the dot count too
      if(g[4][0])
      {
        uint8 od;

        d->offs = xc_double(g[4], &od);

        if(od > d->dec)
          d->dec = od;
      }
    }
  }
  //v1.01d2: LIST,shift,mask,name0/name1/...: the value (bits by shift / mask) as a name
  else if(i2cd_streq(f[4], "LIST"))
  {
    d->list   = 1;
    d->r.type = I2CD_DEC;

    if(f[5])
    {
      for(k = 0; k < 3; k++)
        g[k] = (char *)"";

      xc_fields(f[5], g, 3);

      if(i2cd_hexval(g[0], &x)) d->shift = (uint8)((x > 31) ? 31 : x);
      if(i2cd_hexval(g[1], &x)) d->mask  = x;

      i2cd_copy(d->r.extra, g[2], I2CD_EXTRA);
    }
  }
  else
  {
    d->r.type = i2cd_type(f[4]);

    if(f[5])
      i2cd_copy(d->r.extra, f[5], I2CD_EXTRA);
  }

  c->ndata++;
}

//v1.01c9: a decimal number (DMX START= / CH=), 0 when none
static uint32 xc_decval(const char *s)
{
  uint32 v = 0;

  while(*s == ' ')
    s++;

  for(; (*s >= '0') && (*s <= '9'); s++)
    v = (v * 10) + (uint32)(*s - '0');

  return(v);
}

//v1.01d9: SIG=id,byte,bit,bits,name,U|S,scale,offset,unit (byte, bit, bits decimal; scale, offset decimal with a
//dot): the value from the byte "byte" on, the bytes put together by ORDER (BE for CAN), shifted right by "bit" and
//"bits" long; shown as name = value x scale + offset unit. The same as a DATA line with its shift and mask
//v1.01d9: v in hex without 0x
static char *xc_hex(char *p, uint32 v)
{
  int32 k = 28;

  while((k > 0) && !((v >> k) & 15))
    k -= 4;

  for(; k >= 0; k -= 4)
    *p++ = "0123456789ABCDEF"[(v >> k) & 15];

  *p = 0;
  return(p);
}

static void xc_sig(XCCHIP *c, char *v)
{
  char   *f[9], t[128], *p, *end = t + 127;
  uint32  n = xc_fields(v, f, 9), by, bit, bits, len, mask;

  if(n < 5)
    return;

  by   = xc_decval(f[1]);
  bit  = xc_decval(f[2]);
  bits = xc_decval(f[3]);

  if(!bits || ((bit + bits) > 32))
    return;

  len  = (bit + bits + 7) / 8;
  mask = (bits >= 32) ? 0xFFFFFFFF : ((1u << bits) - 1);

  //id,offset,length,name,type,scale,unit,shift,mask,offset (the numbers of DATA in hex)
  p = i2c_str(t, f[0], end);
  p = i2c_str(p, ",", end);
  p = xc_hex(p, by);
  p = i2c_str(p, ",", end);
  p = xc_hex(p, len);
  p = i2c_str(p, ",", end);
  p = i2c_str(p, f[4], end);
  p = i2c_str(p, ",", end);
  p = i2c_str(p, (n > 5) ? f[5] : "U", end);
  p = i2c_str(p, ",", end);
  p = i2c_str(p, (n > 6) ? f[6] : "1", end);
  p = i2c_str(p, ",", end);
  p = i2c_str(p, (n > 8) ? f[8] : "", end);
  p = i2c_str(p, ",", end);
  p = xc_hex(p, bit);
  p = i2c_str(p, ",", end);
  p = xc_hex(p, mask);
  p = i2c_str(p, ",", end);
  i2c_str(p, (n > 7) ? f[7] : "0", end);

  xc_data(c, t);
}

//Parse a file into xc_tmp; 1 when it has a NAME
static uint32 xc_parse(char *t, uint32 kind)
{
  XCCHIP *c = &xc_tmp;
  char   *line, *eq, *v, *f[4];
  uint32  x, k;

  memset(c, 0, sizeof(XCCHIP));
  c->family = -1;
  //c->be     = (kind == XC_SPI);
  c->be     = (kind == XC_SPI) || (kind == XC_CAN);     //v1.01c8: CAN values big endian (as OBD-II A * 256 + B)

  while(*t)
  {
    line = t;

    while(*t && (*t != '\n') && (*t != '\r'))
      t++;

    while((*t == '\n') || (*t == '\r'))
      *t++ = 0;

    while(*line == ' ')
      line++;

    if((*line == '#') || (*line == 0))
      continue;

    for(eq = line; *eq && (*eq != '='); eq++);

    if(!*eq)
      continue;

    *eq = 0;
    v = eq + 1;

    //if(i2cd_streq(line, "NAME"))         i2cd_copy(c->name, v, I2CD_NAME);
    if(i2cd_streq(line, "NAME"))         i2cd_copy(c->name, v, sizeof(c->name));     //v1.01c3: up to 56 characters
    else if(i2cd_streq(line, "SHORT"))   i2cd_copy(c->shortn, v, sizeof(c->shortn));
    else if(i2cd_streq(line, "CAT"))     i2cd_copy(c->cat, v, sizeof(c->cat));     //v1.01d7: the tab (LIN: AR6000 ...)
    //else if(i2cd_streq(line, "PINS"))    i2cd_copy(c->pins, v, sizeof(c->pins));     //v1.01c6
    else if(i2cd_streq(line, "PINS"))    { if(!c->pins[1][0]) i2cd_copy(c->pins[c->pins[0][0] ? 1 : 0], v, DEC_PINS); }     //v1.01c7: the first two lines
    else if(i2cd_streq(line, "FAMILY"))  { if(i2cd_hexval(v, &x)) c->family = (int16)(x & 0xFF); }
    else if(i2cd_streq(line, "FRAME"))   { i2cd_hexval(v, &x); c->frame = (x != 0); }
    else if(i2cd_streq(line, "ORDER"))   c->be = i2cd_streq(v, "BE");
    else if(i2cd_streq(line, "DATA"))    xc_data(c, v);
    else if(i2cd_streq(line, "SIG"))     xc_sig(c, v);     //v1.01d9: a CAN signal by its bits (simple DBC)
    //v1.01c9: DMX: START=start address (decimal), CH=channel of the fixture (decimal, from 1),name
    else if(i2cd_streq(line, "START"))
      c->start = (uint16)xc_decval(v);
    else if(i2cd_streq(line, "CH") && (c->ncmd < XC_MAXCMDS))
    {
      k = xc_fields(v, f, 4);

      if((k < 2) || !xc_decval(f[0]))
        continue;

      c->cmd[c->ncmd].code   = 0;
      c->cmd[c->ncmd].naddr  = 0;
      c->cmd[c->ncmd].ndummy = 0;
      c->cmd[c->ncmd].id     = xc_decval(f[0]);
      i2cd_copy(c->cmd[c->ncmd].name, f[1], I2CD_RNAME);
      c->ncmd++;
    }
    //v1.01c8: CAN: ID=hex id,name[,EXT]; an ID above 7FF is extended too
    else if(i2cd_streq(line, "ID") && (c->ncmd < XC_MAXCMDS))
    {
      k = xc_fields(v, f, 4);

      if((k < 2) || !i2cd_hexval(f[0], &x))
        continue;

      c->cmd[c->ncmd].code   = 0;
      c->cmd[c->ncmd].naddr  = 0;
      c->cmd[c->ncmd].ndummy = 0;
      c->cmd[c->ncmd].id     = (x & 0x1FFFFFFF) | ((((k > 2) && i2cd_streq(f[2], "EXT")) || (x > 0x7FF)) ? 0x80000000 : 0);
      i2cd_copy(c->cmd[c->ncmd].name, f[1], I2CD_RNAME);
      c->ncmd++;
    }
    else if(i2cd_streq(line, "CMD") && (c->ncmd < XC_MAXCMDS))
    {
      k = xc_fields(v, f, 4);

      if((k < 2) || !i2cd_hexval(f[0], &x))
        continue;

      c->cmd[c->ncmd].code   = (uint8)x;
      c->cmd[c->ncmd].naddr  = 0;
      c->cmd[c->ncmd].ndummy = 0;
      i2cd_copy(c->cmd[c->ncmd].name, f[1], I2CD_RNAME);

      if((k > 2) && i2cd_hexval(f[2], &x)) c->cmd[c->ncmd].naddr  = (uint8)((x > 4) ? 4 : x);
      if((k > 3) && i2cd_hexval(f[3], &x)) c->cmd[c->ncmd].ndummy = (uint8)((x > 4) ? 4 : x);

      c->ncmd++;
    }
  }

  if(!c->shortn[0])
    i2cd_copy(c->shortn, c->name, sizeof(c->shortn));

  return(c->name[0] != 0);
}

//xc_tmp into the list in name order
static void xc_insert(void)
{
  uint32 i, k;

  if(xc_n >= XC_MAXCHIPS)
    return;

  for(i = 0; i < xc_n; i++)
  {
    for(k = 0; xc_tmp.name[k] && (xc_tmp.name[k] == xc[i].name[k]); k++);

    if((uint8)xc_tmp.name[k] < (uint8)xc[i].name[k])
      break;
  }

  for(k = xc_n; k > i; k--)
    xc[k] = xc[k - 1];

  xc[i] = xc_tmp;
  xc_n++;
}

//The first chip choice that is a chip: 1-Wire 2 (0 Auto, 1 Off), SPI 1 (0 Off)
static uint32 xc_first(uint32 kind)
{
  //return((kind == XC_OW) ? 2 : 1);
  return(((kind == XC_OW) || (kind == XC_LIN)) ? 2 : 1);     //v1.01d7: LIN 0 Auto, 1 Off
}

static uint8 *xc_choice(uint32 kind)
{
  //return((kind == XC_OW) ? &scope_ow_chip : &scope_spi_chip);
  //return((kind == XC_OW) ? &scope_ow_chip : (kind == XC_CAN) ? &scope_can_chip : &scope_spi_chip);     //v1.01c8
  //return((kind == XC_OW) ? &scope_ow_chip : (kind == XC_CAN) ? &scope_can_chip : (kind == XC_DMX) ? &scope_dmx_chip : &scope_spi_chip);     //v1.01c9
  return((kind == XC_OW) ? &scope_ow_chip : (kind == XC_CAN) ? &scope_can_chip : (kind == XC_DMX) ? &scope_dmx_chip :
         (kind == XC_LIN) ? &scope_lin_chip : &scope_spi_chip);     //v1.01d2: + LIN
}

//v1.01c8: the chip file kind of the protocol (1-Wire, SPI, CAN), XC_KINDS for the others
static uint32 dec_xc_kind(void)
{
  //return((scope_dec_proto == DEC_1WIRE) ? XC_OW : (scope_dec_proto == DEC_SPI) ? XC_SPI : (scope_dec_proto == DEC_CAN) ? XC_CAN :
  //       (scope_dec_proto == DEC_DMX) ? XC_DMX : XC_KINDS);     //v1.01c9: + DMX
  return((scope_dec_proto == DEC_1WIRE) ? XC_OW : (scope_dec_proto == DEC_SPI) ? XC_SPI : (scope_dec_proto == DEC_CAN) ? XC_CAN :
         (scope_dec_proto == DEC_DMX) ? XC_DMX : (scope_dec_proto == DEC_LIN) ? XC_LIN : XC_KINDS);     //v1.01d2: + LIN
}

//The chosen chip kept by its SHORT name
static void xc_keep(uint32 kind)
{
  uint32 c = *xc_choice(kind), i;

  for(i = 0; i < 8; i++)
    xc_chosen[kind][i] = 0;

  if((c >= xc_first(kind)) && ((c - xc_first(kind)) < xc_n))
    i2cd_copy(xc_chosen[kind], xc[c - xc_first(kind)].shortn, 8);
}

//The chips of \ow_chips\ or \spi_chips\ (each time the List opens); the choice found again by its name
static void xc_load(uint32 kind)
{
  DIR     dir;
  FILINFO fno;
  FIL     fp;
  UINT    br;
  char    path[48];
  //const char *folder = (kind == XC_OW) ? "\\ow_chips" : "\\spi_chips";
  //const char *folder = (kind == XC_OW) ? "\\chips\\ow" : "\\chips\\spi";     //v1.01c2: all chip folders in chips
  //const char *folder = (kind == XC_OW) ? "\\chips\\ow" : (kind == XC_CAN) ? "\\chips\\can" : "\\chips\\spi";     //v1.01c8: + CAN
  //const char *folder = (kind == XC_OW) ? "\\chips\\ow" : (kind == XC_CAN) ? "\\chips\\can" : (kind == XC_DMX) ? "\\chips\\dmx" : "\\chips\\spi";     //v1.01c9
  const char *folder = (kind == XC_OW) ? "\\chips\\ow" : (kind == XC_CAN) ? "\\chips\\can" : (kind == XC_DMX) ? "\\chips\\dmx" :
                       (kind == XC_LIN) ? "\\chips\\lin" : "\\chips\\spi";     //v1.01d2: + LIN
  uint32  i, k, len;
  uint8  *ch = xc_choice(kind);

  xc_n      = 0;
  xc_loaded = (int32)kind;

  if(f_opendir(&dir, folder) == FR_OK)
  {
    while((xc_n < XC_MAXCHIPS) && (f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
    {
      if(fno.fattrib & AM_DIR)
        continue;

      for(len = 0; fno.fname[len]; len++);

      if((len < 5) || (len > 30) || !i2cd_streq(&fno.fname[len - 4], ".txt") || i2cd_streq(fno.fname, "README.txt"))
        continue;

      k = 0;
      for(i = 0; folder[i]; i++) path[k++] = folder[i];
      path[k++] = '\\';
      for(i = 0; i < len; i++) path[k++] = fno.fname[i];
      path[k] = 0;

      if(f_open(&fp, path, FA_READ) != FR_OK)
        continue;

      br = 0;

      if(f_read(&fp, i2cd_file, sizeof(i2cd_file) - 1, &br) != FR_OK)
        br = 0;

      f_close(&fp);
      i2cd_file[br] = 0;

      if(br && xc_parse(i2cd_file, kind))
      {
        i2cd_copy(xc_tmp.file, fno.fname, sizeof(xc_tmp.file));     //v1.01d9
        xc_insert();
      }
    }

    f_closedir(&dir);
  }

  //The kept name
  if(xc_chosen[kind][0])
  {
    *ch = 0;

    for(i = 0; i < xc_n; i++)
      if(i2cd_streq(xc[i].shortn, xc_chosen[kind]))
        *ch = (uint8)(i + xc_first(kind));
  }

  if(*ch >= (xc_n + xc_first(kind)))
    *ch = 0;
}

//The chip of a 1-Wire family code, -1 none
static int32 xc_for_family(uint32 fam)
{
  uint32 i;

  for(i = 0; i < xc_n; i++)
    if(xc[i].family == (int16)fam)
      return((int32)i);

  return(-1);
}

//The command of a chip, 0 none
static const XCCMD *xc_cmd(const XCCHIP *c, uint32 code)
{
  uint32 i;

  for(i = 0; c && (i < c->ncmd); i++)
    if(c->cmd[i].code == code)
      return(&c->cmd[i]);

  return(0);
}

//The Info of the data byte at place n after command cmd (-1: frame mode), bytes b[0..n] of the command so far
#if 0     //v1.01d2: the value part in xc_value_text (offset, LIST), the condition with a mask; below
static void xc_data_info(char *p, char *end, const XCCHIP *c, int32 cmd, const uint8 *b, uint32 n)
{
  const XCDATA *d;
  uint32 i, k, v;
  int32  sv;
  char   t[24];

  for(i = 0; c && (i < c->ndata); i++)
  {
    d = &c->data[i];

    //v1.01c8: CAN: the line of the frame's ID (or any), and its condition byte (already in b) when it has one
    if(cmd == XC_CMD_CAN)
    {
      if(((d->cmd != -1) && (d->cid != (can_ann_id & 0x1FFFFFFF))) || (n < d->off) || (n >= (uint32)(d->off + d->len)) ||
         (d->cond && ((d->coff > n) || (b[d->coff] != d->cval))))
        continue;
    }
    else
    if(((d->cmd != cmd) && (d->cmd != -1)) || (n < d->off) || (n >= (uint32)(d->off + d->len)))
      continue;

    p = i2c_str(p, d->r.name, end);

    //Not the last byte of the value yet
    if(n != (uint32)(d->off + d->len - 1))
      return;

    for(k = 0, v = 0; k < d->len; k++)
      v = c->be ? ((v << 8) | b[d->off + k]) : (v | ((uint32)b[d->off + k] << (8 * k)));

    p = i2c_str(p, " = ", end);

    if(!d->num)
    {
      i2cd_value(p, end, &d->r, v, d->len * 8);
      return;
    }

    //A number: sign, shift, mask, scale, unit
    if(d->sign && (d->len < 4) && (v & (1u << ((d->len * 8) - 1))))
      v |= 0xFFFFFFFFu << (d->len * 8);

    sv = d->sign ? ((int32)v >> d->shift) : (int32)(v >> d->shift);

    if(d->mask)
      sv = (int32)((uint32)sv & d->mask);

    if((d->scale == 1.0) && !d->dec)
      scope_print_decimal(t, (sv < 0) ? -sv : sv, 0, (sv < 0) ? 1 : 0);
    else
    {
      double x = (double)sv * d->scale;
      int32  w, f, m = 1;

      for(k = 0; k < d->dec; k++)
        m *= 10;

      w = (int32)((x < 0) ? -x : x);
      f = (int32)((((x < 0) ? -x : x) - (double)w) * (double)m + 0.5);

      if(f >= m)
      {
        w++;
        f -= m;
      }

      {
        char *q = t;

        if(x < 0) *q++ = '-';
        q = scope_print_decimal(q, w, 0, 0);

        if(d->dec)
        {
          int32 dd;

          *q++ = '.';

          for(dd = m / 10; dd >= 1; dd /= 10)
            *q++ = '0' + ((f / dd) % 10);
        }

        *q = 0;
      }
    }

    p = i2c_str(p, t, end);

    if(d->r.extra[0])
    {
      p = i2c_str(p, " ", end);
      i2c_str(p, d->r.extra, end);
    }

    return;
  }

  i2c_str(p, "Data", end);
}
#endif

//v1.01d2: the value of the DATA line d from the bytes b (all of it there): "value unit" or the name of a LIST
static char *xc_value_text(char *p, char *end, const XCCHIP *c, const XCDATA *d, const uint8 *b)
{
  uint32 k, v;
  int32  sv;
  char   t[24];

  for(k = 0, v = 0; k < d->len; k++)
    v = c->be ? ((v << 8) | b[d->off + k]) : (v | ((uint32)b[d->off + k] << (8 * k)));

  //LIST: the bits by shift / mask, the name in the '/' separated list (the number when the list is shorter)
  if(d->list)
  {
    const char *e = d->r.extra;

    v >>= d->shift;

    if(d->mask)
      v &= d->mask;

    for(k = 0; *e && (k < v); e++)
      if(*e == '/')
        k++;

    if(!*e || (k < v))
      return(scope_print_decimal(p, (int32)v, 0, 0));

    while(*e && (*e != '/') && (p < end))
      *p++ = *e++;

    *p = 0;
    return(p);
  }

  if(!d->num)
    return(i2cd_value(p, end, &d->r, v, d->len * 8));

  //A number: sign, shift, mask, scale, offset, unit
  if(d->sign && (d->len < 4) && (v & (1u << ((d->len * 8) - 1))))
    v |= 0xFFFFFFFFu << (d->len * 8);

  sv = d->sign ? ((int32)v >> d->shift) : (int32)(v >> d->shift);

  if(d->mask)
    sv = (int32)((uint32)sv & d->mask);

  if((d->scale == 1.0) && !d->dec && (d->offs == 0.0))
    scope_print_decimal(t, (sv < 0) ? -sv : sv, 0, (sv < 0) ? 1 : 0);
  else
  {
    double x = ((double)sv * d->scale) + d->offs;
    int32  w, f, m = 1;

    for(k = 0; k < d->dec; k++)
      m *= 10;

    w = (int32)((x < 0) ? -x : x);
    f = (int32)((((x < 0) ? -x : x) - (double)w) * (double)m + 0.5);

    if(f >= m)
    {
      w++;
      f -= m;
    }

    {
      char *q = t;

      if(x < 0) *q++ = '-';
      q = scope_print_decimal(q, w, 0, 0);

      if(d->dec)
      {
        int32 dd;

        *q++ = '.';

        for(dd = m / 10; dd >= 1; dd /= 10)
          *q++ = '0' + ((f / dd) % 10);
      }

      *q = 0;
    }
  }

  p = i2c_str(p, t, end);

  if(d->r.extra[0])
  {
    p = i2c_str(p, " ", end);
    p = i2c_str(p, d->r.extra, end);
  }

  return(p);
}

//v1.01d2: the condition of a DATA line (CAN / LIN: the byte at coff, already in b[0..n], with the mask)
static uint32 xc_cond_ok(const XCDATA *d, const uint8 *b, uint32 n)
{
  return(!d->cond || ((d->coff <= n) && ((b[d->coff] & d->cmask) == d->cval)));
}

static void xc_data_info(char *p, char *end, const XCCHIP *c, int32 cmd, const uint8 *b, uint32 n)
{
  const XCDATA *d;
  uint32 i;

  for(i = 0; c && (i < c->ndata); i++)
  {
    d = &c->data[i];

    //v1.01c8: CAN: the line of the frame's ID (or any), and its condition byte (already in b) when it has one
    if(cmd == XC_CMD_CAN)
    {
      if(((d->cmd != -1) && (d->cid != (can_ann_id & 0x1FFFFFFF))) || (n < d->off) || (n >= (uint32)(d->off + d->len)) ||
         !xc_cond_ok(d, b, n))
        continue;
    }
    else
    if(((d->cmd != cmd) && (d->cmd != -1)) || (n < d->off) || (n >= (uint32)(d->off + d->len)))
      continue;

    p = i2c_str(p, d->r.name, end);

    //Not the last byte of the value yet
    if(n != (uint32)(d->off + d->len - 1))
      return;

    p = i2c_str(p, " = ", end);
    xc_value_text(p, end, c, d, b);
    return;
  }

  i2c_str(p, "Data", end);
}

//v1.01d2: LIN: all values of the frame with the ID id that end in its data byte n (several signals share a byte):
//"name value, name value"; 0 when none ends here
static uint32 xc_lin_info(char *p, char *end, const XCCHIP *c, uint32 id, const uint8 *b, uint32 n)
{
  const XCDATA *d;
  uint32 i, any = 0;

  for(i = 0; c && (i < c->ndata); i++)
  {
    d = &c->data[i];

    if(((d->cmd != -1) && (d->cid != id)) || (n != (uint32)(d->off + d->len - 1)) || !xc_cond_ok(d, b, n))
      continue;

    if(any)
      p = i2c_str(p, ", ", end);

    p = i2c_str(p, d->r.name, end);
    p = i2c_str(p, " ", end);
    p = xc_value_text(p, end, c, d, b);
    any = 1;
  }

  return(any);
}

//v1.01c2: the Info of the SPI words: per frame the command (chip's CMD), its address and dummy bytes, the data values
static void spi_annotate(void)
{
  static uint8 b[64];
  const XCCHIP *c = 0;
  const XCCMD  *cm = 0;
  uint8  ab[4] = { 0, 0, 0, 0 };
  uint32 e, k, nb = 0, pos = 0, nw;
  int32  cmd = -1;
  char  *p, *end;

  if(scope_dec_proto != DEC_SPI)
    return;

  if((scope_spi_chip >= 1) && ((uint32)(scope_spi_chip - 1) < xc_n))
    c = &xc[scope_spi_chip - 1];

  for(e = 0; e < i2c_nev; e++)
  {
    p   = i2ct_info[e];
    end = &i2ct_info[e][I2C_INFO_LEN - 1];
    *p  = 0;

    if(i2c_ev[e].type == DEC_EV_SPIFRAME)
    {
      nb  = 0;
      pos = 0;
      cmd = -1;
      cm  = 0;
      continue;
    }

    if(!c || (i2c_ev[e].type != DEC_EV_SPIWORD))
      continue;

    //The word as 1 or 2 bytes
    nw = scope_spi_16 ? 2 : 1;

    for(k = 0; k < nw; k++, pos++)
    {
      uint8 x = (uint8)(scope_spi_16 ? ((k == 0) ? (i2c_ev[e].v16 >> 8) : i2c_ev[e].v16) : i2c_ev[e].v16);

      //16 bit words: the Info of both bytes, "high / low"
      if(k)
      {
        for(p = i2ct_info[e]; *p; p++);

        if(p != i2ct_info[e])
          p = i2c_str(p, " / ", end);
      }
      else
        p = i2ct_info[e];

      *p  = 0;

      if(c->frame)
      {
        if(pos < sizeof(b)) b[pos] = x;
        if(pos < sizeof(b)) xc_data_info(p, end, c, -1, b, pos);
        continue;
      }

      if(pos == 0)
      {
        cmd  = x;
        cm   = xc_cmd(c, x);
        nb   = 0;
        i2c_str(p, cm ? cm->name : "?", end);
      }
      else if(cm && (pos <= cm->naddr))
      {
        ab[pos - 1] = x;

        if(pos == cm->naddr)
        {
          char t[4];
          uint32 i;

          p = i2c_str(p, "Addr = 0x", end);

          for(i = 0; i < cm->naddr; i++)
          {
            i2c_hex2(t, ab[i]);
            t[2] = 0;
            p = i2c_str(p, t, end);
          }
        }
        else
          i2c_str(p, "Addr", end);
      }
      else if(cm && (pos <= (uint32)(cm->naddr + cm->ndummy)))
        i2c_str(p, "Dummy", end);
      else
      {
        if(nb < sizeof(b)) b[nb] = x;
        if(nb < sizeof(b)) xc_data_info(p, end, c, cmd, b, nb);
        nb++;
      }
    }
  }
}

//v1.01c2: the chip choice of 1-Wire / SPI from a list (the Chip button of the List)
static const char *xc_choice_name(uint32 i, char *buf)
{
  //uint32 kind = (scope_dec_proto == DEC_1WIRE) ? XC_OW : XC_SPI, f = xc_first(kind);
  uint32 kind = dec_xc_kind(), f = xc_first(kind);     //v1.01c8: + CAN

  if(kind == XC_OW)
  {
    if(i == 0) return("Auto (family code)");
    if(i == 1) return("Off");
  }
  else if(kind == XC_LIN)     //v1.01d7
  {
    if(i == 0) return("Auto (version only, LIN 1.x/2.x)");
    if(i == 1) return("Off (raw frames)");
  }
  else if(i == 0)
    return("Off");

  //i2c_str(buf, xc[i - f].name, buf + 40);
  i2c_str(buf, xc[i - f].name, buf + 63);     //v1.01c3: the whole NAME (buf of dec_pick_draw is 64)
  return(buf);
}

static const char *xc_choice_short(void)
{
  //uint32 kind = (scope_dec_proto == DEC_1WIRE) ? XC_OW : XC_SPI, f = xc_first(kind), c = *xc_choice(kind);
  uint32 kind = dec_xc_kind(), f = xc_first(kind), c = *xc_choice(kind);     //v1.01c8: + CAN

  //if((kind == XC_OW) && (c == 0)) return("Auto");
  if(((kind == XC_OW) || (kind == XC_LIN)) && (c == 0)) return("Auto");     //v1.01d7: + LIN
  if(c < f) return("Off");
  if((c - f) < xc_n) return(xc[c - f].shortn);
  return("Off");
}

#if 0     //v1.01d8: the LIN window by tab_pick (below)
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d7: the LIN chip / configuration in a window like the I2C chips: a tab per CAT= of the files of \chips\lin (AR6000
//now; "Other" for a file without CAT), the files of the tab in a list dragged with the finger, Auto (the checksum
//version only, LIN 1.x / 2.x) and Off (raw frames) at the top of each tab. x, y, w, h: the window (the List: as the I2C
//chips, the decoder window: over it). 1 when a choice was taken
#define LINP_TABS     6
#define LINP_TAB_W    82

static char   linp_cat[LINP_TABS][12];
static uint32 linp_ncat;
static uint8  linp_tab = 0;
static uint8  linp_list[XC_MAXCHIPS + 2];
static uint32 linp_n;

static const char *linp_cat_of(uint32 i)
{
  return(xc[i].cat[0] ? xc[i].cat : "Other");
}

//The tabs: the categories in the order of the files (sorted by name)
static void linp_tabs(void)
{
  uint32 i, k;

  linp_ncat = 0;

  for(i = 0; i < xc_n; i++)
  {
    for(k = 0; (k < linp_ncat) && !i2cd_streq(linp_cat[k], linp_cat_of(i)); k++);

    if((k == linp_ncat) && (linp_ncat < LINP_TABS))
      i2cd_copy(linp_cat[linp_ncat++], linp_cat_of(i), sizeof(linp_cat[0]));
  }

  if(!linp_ncat)
    i2cd_copy(linp_cat[linp_ncat++], "Files", sizeof(linp_cat[0]));

  if(linp_tab >= linp_ncat)
    linp_tab = 0;
}

//The rows of the tab: Auto, Off, then its files
static void linp_filter(void)
{
  uint32 i;

  linp_n = 0;
  linp_list[linp_n++] = 0;
  linp_list[linp_n++] = 1;

  for(i = 0; i < xc_n; i++)
    if(i2cd_streq(linp_cat_of(i), linp_cat[linp_tab]))
      linp_list[linp_n++] = (uint8)(i + 2);
}

static void linp_draw(int32 x, int32 y, int32 w, int32 h, int32 rows, int32 top)
{
  int32  r, ry, t, tx, ty = y + 46, y0 = y + 92;
  uint32 c;
  char   nm[64], num[8];

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(x, y, w, h);
  display_set_fg_color(0x0000C0C0);
  display_draw_rect(x, y, w, h);

  display_set_font(&font_3);
  display_set_fg_color(0x0000E0E0);
  display_text(x + 12, y + 12, "LIN chip / configuration");

  //The tabs, Close at the right end of their row
  for(t = 0; t < (int32)linp_ncat; t++)
  {
    tx = x + 8 + (t * LINP_TAB_W);

    display_set_fg_color((t == linp_tab) ? ORANGE_COLOR : MIDLEGREY_COLOR);
    display_fill_rounded_rect(tx, ty, LINP_TAB_W - 4, 36, 3);
    display_set_fg_color((t == linp_tab) ? BLACK_COLOR : WHITE_COLOR);
    display_text(tx + ((LINP_TAB_W - 4 - (int32)scope_text_width(linp_cat[t])) / 2), ty + 10, (int8 *)linp_cat[t]);
  }

  tx = x + w - 8 - (LINP_TAB_W - 4);
  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(tx, ty, LINP_TAB_W - 4, 36, 3);
  display_set_fg_color(0x00E08080);
  display_draw_rounded_rect(tx, ty, LINP_TAB_W - 4, 36, 3);
  display_set_fg_color(WHITE_COLOR);
  display_text(tx + ((LINP_TAB_W - 4 - (int32)scope_text_width("Close")) / 2), ty + 10, "Close");

  for(r = 0; (r < rows) && ((uint32)(top + r) < linp_n); r++)
  {
    c  = linp_list[top + r];
    ry = y0 + (r * I2CC2_ROW_H);

    display_set_fg_color((c == scope_lin_chip) ? 0x0040C040 : ((r & 1) ? 0x00303030 : 0x00262626));
    display_fill_rounded_rect(x + 8, ry, w - 16, I2CC2_ROW_H - 4, 3);
    display_set_fg_color((c == scope_lin_chip) ? BLACK_COLOR : WHITE_COLOR);

    //The number of the file (all files), Auto / Off without
    if(c >= 2)
    {
      i2c_str(scope_print_decimal(num, c - 1, 0, 0), ".", num + 7);
      display_text(x + 20, ry + 12, (int8 *)num);
    }

    display_text(x + 60, ry + 12, (int8 *)xc_choice_name(c, nm));
  }

  if(!xc_n)
  {
    display_set_fg_color(LIGHTGREY1_COLOR);
    display_text(x + 20, y0 + (2 * I2CC2_ROW_H) + 12, "No file in \\chips\\lin\\");
  }

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(x, y, w + 1, h + 1);
}

static uint32 lin_chip_pick(int32 x, int32 y, int32 w, int32 h)
{
  int32  rows = (h - 100) / I2CC2_ROW_H, top = 0, maxtop, x0, y0, top0, nt, moved, r, ty = y + 46, y0r = y + 92;
  uint32 i;

  if(xc_loaded != XC_LIN)
    xc_load(XC_LIN);

  tp_i2c_wait_for_touch_release();

  //The tab of the chosen file
  linp_tabs();

  if((scope_lin_chip >= 2) && ((uint32)(scope_lin_chip - 2) < xc_n))
    for(i = 0; i < linp_ncat; i++)
      if(i2cd_streq(linp_cat[i], linp_cat_of(scope_lin_chip - 2)))
        linp_tab = (uint8)i;

  linp_filter();
  maxtop = ((int32)linp_n > rows) ? ((int32)linp_n - rows) : 0;

  //The chosen row in view
  for(i = 0; i < linp_n; i++)
    if(linp_list[i] == scope_lin_chip)
      top = (int32)i - (rows / 2);

  if(top > maxtop) top = maxtop;
  if(top < 0)      top = 0;

  linp_draw(x, y, w, h, rows, top);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x0 = xtouch;
    y0 = ytouch;

    //Outside or Close
    if((x0 < x) || (x0 > (x + w)) || (y0 < y) || (y0 > (y + h)) ||
       ((y0 >= ty) && (y0 < (ty + 36)) && (x0 >= (x + w - 8 - (LINP_TAB_W - 4)))))
    {
      tp_i2c_wait_for_touch_release();
      return(0);
    }

    //A tab
    if((y0 >= ty) && (y0 < (ty + 36)))
    {
      r = (x0 - (x + 8)) / LINP_TAB_W;

      if((x0 >= (x + 8)) && (r >= 0) && (r < (int32)linp_ncat))
      {
        linp_tab = (uint8)r;
        linp_filter();
        top    = 0;
        maxtop = ((int32)linp_n > rows) ? ((int32)linp_n - rows) : 0;
        linp_draw(x, y, w, h, rows, top);
      }

      tp_i2c_wait_for_touch_release();
      continue;
    }

    //Drag moves the rows, a tap without moving takes a row
    top0  = top;
    moved = 0;

    while(havetouch)
    {
      if((((int32)ytouch - y0) > 8) || ((y0 - (int32)ytouch) > 8))
        moved = 1;

      nt = top0 + ((y0 - (int32)ytouch) / I2CC2_ROW_H);

      if(nt < 0)      nt = 0;
      if(nt > maxtop) nt = maxtop;

      if(nt != top)
      {
        top = nt;
        linp_draw(x, y, w, h, rows, top);
      }

      tp_i2c_read_status();
    }

    if(!moved && (y0 >= y0r) && ((y0 - y0r) < (rows * I2CC2_ROW_H)))
    {
      r = top + ((y0 - y0r) / I2CC2_ROW_H);

      if((r >= 0) && ((uint32)r < linp_n))
      {
        scope_lin_chip = linp_list[r];
        xc_keep(XC_LIN);
        return(1);
      }
    }
  }
}

#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d8: the files of the IR decoder: the protocols of \chips\ir\protocols and the remote controls of \chips\ir (both
//described in ir_file_format v1.01d8.txt and \chips\ir\README.txt). A file with an error is kept in the lists (in red,
//"file error" and what is wrong) but not used.
//#define IR_FOLDER       "\\chips\\ir"
#define IR_FOLDER       "\\ir_remotes"     //v1.01e1: the remotes in their own folder (not touched by the chips copy)
#define IR_PFOLDER      "\\chips\\ir\\protocols"

static char     ir_file_buf[8192];
static IRPROTO  irp_tmp;
static IRREMOTE irr_tmp;

//The next line of the text t (the end cut), 0 at the end; comments (#) and empty lines skipped; *v the value after '='
static char *ir_line(char **t, char **v)
{
  char *line, *eq;

  while(**t)
  {
    line = *t;

    while(**t && (**t != '\n') && (**t != '\r'))
      (*t)++;

    while((**t == '\n') || (**t == '\r'))
      *(*t)++ = 0;

    while(*line == ' ')
      line++;

    if((*line == '#') || (*line == 0))
      continue;

    for(eq = line; *eq && (*eq != '='); eq++);

    if(*eq)
    {
      *eq = 0;
      *v  = eq + 1;
    }
    else
      *v = eq;

    //No blanks at the end of the key
    for(eq = line; *eq; eq++);
    while((eq > line) && (eq[-1] == ' '))
      *--eq = 0;

    return(line);
  }

  return(0);
}

//Up to n decimal numbers separated by commas into d: how many (a field that is not a number ends it)
static uint32 ir_nums(char *v, uint32 *d, uint32 n)
{
  char  *f[8];
  uint32 k, i, m = xc_fields(v, f, (n < 8) ? n : 8);

  for(k = 0; k < m; k++)
  {
    while(*f[k] == ' ')
      f[k]++;

    if((*f[k] < '0') || (*f[k] > '9'))
      break;

    d[k] = xc_decval(f[k]);

    for(i = 0; (f[k][i] >= '0') && (f[k][i] <= '9'); i++);
    while(f[k][i] == ' ') i++;

    if(f[k][i])
      break;
  }

  return(k);
}

static void ir_seterr(char *err, const char *what, const char *key)
{
  char *p;

  if(err[0])
    return;

  p = i2c_str(err, what, err + 27);

  if(key)
    i2c_str(p, key, err + 27);
}

//A protocol file into irp_tmp (its error in irp_tmp.err)
static void ir_parse_proto(char *t)
{
  IRPROTO *p = &irp_tmp;
  char    *key, *v, *at;
  uint32   d[8], n, f, nb, i;

  memset(p, 0, sizeof(IRPROTO));
  p->dbl = -1;
  p->stop = 0;

  while((key = ir_line(&t, &v)) != 0)
  {
    //A field for one bit count: ADDR@15=...
    nb = 0;

    for(at = key; *at && (*at != '@'); at++);

    if(*at)
    {
      *at = 0;
      nb  = xc_decval(at + 1);
    }

    f = i2cd_streq(key, "ADDR") ? IRF_ADDR : i2cd_streq(key, "CMD") ? IRF_CMD : i2cd_streq(key, "EXT") ? IRF_EXT :
        i2cd_streq(key, "MODE") ? IRF_MODE : i2cd_streq(key, "TOGGLE") ? IRF_TOGGLE : IR_NFIELDS;

    if(f < IR_NFIELDS)
    {
      if((ir_nums(v, d, 2) != 2) || !d[1] || (d[1] > 16) || ((d[0] + d[1]) > IR_MAXBITS))
        ir_seterr(p->err, "bad ", key);
      else if(p->nf[f] >= IR_FV)
        ir_seterr(p->err, "too many ", key);
      else
      {
        p->f[f][p->nf[f]].start = (uint8)d[0];
        p->f[f][p->nf[f]].len   = (uint8)d[1];
        p->f[f][p->nf[f]].nbits = (uint8)nb;
        p->nf[f]++;
      }

      continue;
    }

    if(nb)
    {
      ir_seterr(p->err, "@ not for ", key);
      continue;
    }

    if(i2cd_streq(key, "NAME"))
      i2cd_copy(p->name, v, sizeof(p->name));
    else if(i2cd_streq(key, "CODING"))
    {
      while(*v == ' ') v++;

      if(i2cd_streq(v, "DISTANCE"))        p->coding = IR_DISTANCE;
      else if(i2cd_streq(v, "WIDTH"))      p->coding = IR_WIDTH;
      else if(i2cd_streq(v, "MANCHESTER")) p->coding = IR_MANCH;
      else ir_seterr(p->err, "bad CODING", 0);

      p->nfix |= 0x80;     //CODING seen (taken away below)
    }
    else if(i2cd_streq(key, "LEADER"))
    {
      if((ir_nums(v, d, 2) != 2) || !d[0] || (d[0] > 65000) || (d[1] > 65000)) ir_seterr(p->err, "bad LEADER", 0);
      else { p->lm = (uint16)d[0]; p->ls = (uint16)d[1]; }
    }
    else if(i2cd_streq(key, "REPEAT"))
    {
      if((ir_nums(v, d, 2) != 2) || !d[0] || (d[0] > 65000) || (d[1] > 65000)) ir_seterr(p->err, "bad REPEAT", 0);
      else { p->rm = (uint16)d[0]; p->rs = (uint16)d[1]; }
    }
    else if(i2cd_streq(key, "BIT"))
    {
      if((ir_nums(v, d, 3) != 3) || !d[0] || !d[1] || !d[2] || (d[0] > 65000) || (d[1] > 65000) || (d[2] > 65000)) ir_seterr(p->err, "bad BIT", 0);
      else { p->t0 = (uint16)d[0]; p->t1 = (uint16)d[1]; p->t2 = (uint16)d[2]; }
    }
    else if(i2cd_streq(key, "HALF"))
    {
      if((ir_nums(v, d, 1) != 1) || !d[0] || (d[0] > 65000)) ir_seterr(p->err, "bad HALF", 0);
      else p->t0 = (uint16)d[0];
    }
    else if(i2cd_streq(key, "ONE"))
    {
      while(*v == ' ') v++;

      if(i2cd_streq(v, "MS"))      p->onems = 1;
      else if(i2cd_streq(v, "SM")) p->onems = 0;
      else ir_seterr(p->err, "bad ONE", 0);
    }
    else if(i2cd_streq(key, "DOUBLE"))
    {
      if((ir_nums(v, d, 1) != 1) || (d[0] >= IR_MAXBITS)) ir_seterr(p->err, "bad DOUBLE", 0);
      else p->dbl = (signed char)d[0];
    }
    else if(i2cd_streq(key, "BITS"))
    {
      n = ir_nums(v, d, 4);

      for(i = 0; i < n; i++)
        if(!d[i] || (d[i] > IR_MAXBITS))
          n = 0;

      if(!n) ir_seterr(p->err, "bad BITS", 0);

      for(i = 0; i < n; i++)
        p->nb[i] = (uint8)d[i];

      p->nnb = (uint8)n;
    }
    else if(i2cd_streq(key, "ORDER"))
    {
      while(*v == ' ') v++;

      if(i2cd_streq(v, "MSB"))      p->msb = 1;
      else if(i2cd_streq(v, "LSB")) p->msb = 0;
      else ir_seterr(p->err, "bad ORDER", 0);
    }
    else if(i2cd_streq(key, "STOP"))
    {
      if(ir_nums(v, d, 1) != 1) ir_seterr(p->err, "bad STOP", 0);
      else p->stop = (d[0] != 0);
    }
    else if(i2cd_streq(key, "INVERSE") || i2cd_streq(key, "EQUAL"))
    {
      if((ir_nums(v, d, 3) != 3) || !d[2] || ((d[0] + d[2]) > IR_MAXBITS) || ((d[1] + d[2]) > IR_MAXBITS)) ir_seterr(p->err, "bad ", key);
      else if(p->nchk >= IR_MAXCHK) ir_seterr(p->err, "too many checks", 0);
      else
      {
        p->chk[p->nchk].a   = (uint8)d[0];
        p->chk[p->nchk].b   = (uint8)d[1];
        p->chk[p->nchk].len = (uint8)d[2];
        p->chk[p->nchk].eq  = i2cd_streq(key, "EQUAL") ? 1 : 0;
        p->nchk++;
      }
    }
    else if(i2cd_streq(key, "XOR"))
    {
      //v1.01d8: XOR=dest,len,src1,src2[,..6]: bits dest .. are the XOR of the fields of len bits at src1, src2 ..
      n = ir_nums(v, d, 8);

      if((n < 4) || !d[1] || ((d[0] + d[1]) > IR_MAXBITS)) ir_seterr(p->err, "bad XOR", 0);
      else if(p->nchk >= IR_MAXCHK) ir_seterr(p->err, "too many checks", 0);
      else
      {
        p->chk[p->nchk].a    = (uint8)d[0];
        p->chk[p->nchk].len  = (uint8)d[1];
        p->chk[p->nchk].eq   = 2;
        p->chk[p->nchk].nsrc = (uint8)(n - 2);

        for(i = 2; i < n; i++)
        {
          if((d[i] + d[1]) > IR_MAXBITS) ir_seterr(p->err, "bad XOR", 0);
          p->chk[p->nchk].src[i - 2] = (uint8)d[i];
        }

        p->nchk++;
      }
    }
    else if(i2cd_streq(key, "FIXED"))
    {
      if((ir_nums(v, d, 2) != 2) || (d[0] >= IR_MAXBITS) || (d[1] > 1)) ir_seterr(p->err, "bad FIXED", 0);
      else if((p->nfix & 0x7F) >= IR_MAXFIX) ir_seterr(p->err, "too many FIXED", 0);
      else
      {
        p->fixpos[p->nfix & 0x7F] = (uint8)d[0];
        p->fixval[p->nfix & 0x7F] = (uint8)d[1];
        p->nfix++;
      }
    }
    else if(i2cd_streq(key, "CMDBIT"))
    {
      char  *fv[3];
      uint32 m = xc_fields(v, fv, 3);

      if((m < 2) || (p->ncbit >= 2)) ir_seterr(p->err, "bad CMDBIT", 0);
      else
      {
        p->cbpos[p->ncbit]   = (uint8)xc_decval(fv[0]);
        p->cbshift[p->ncbit] = (uint8)xc_decval(fv[1]);
        p->cbinv[p->ncbit]   = (m > 2) && i2cd_streq(fv[2] + ((fv[2][0] == ' ') ? 1 : 0), "INV");

        if((p->cbpos[p->ncbit] >= IR_MAXBITS) || (p->cbshift[p->ncbit] > 15)) ir_seterr(p->err, "bad CMDBIT", 0);

        p->ncbit++;
      }
    }
    else
      ir_seterr(p->err, "unknown key ", key);
  }

  //What every protocol needs
  if(!(p->nfix & 0x80))                          ir_seterr(p->err, "no CODING", 0);
  else if((p->coding != IR_MANCH) && !p->t1)     ir_seterr(p->err, "no BIT", 0);
  else if((p->coding == IR_MANCH) && !p->t0)     ir_seterr(p->err, "no HALF", 0);
  else if((p->coding == IR_DISTANCE) && !p->stop) ir_seterr(p->err, "DISTANCE needs STOP=1", 0);
  else if(!p->nf[IRF_CMD])                       ir_seterr(p->err, "no CMD", 0);

  if(!p->name[0])
    ir_seterr(p->err, "no NAME", 0);

  p->nfix &= 0x7F;
}

//A remote control file into irr_tmp (its error in irr_tmp.err)
static void ir_parse_remote(char *t)
{
  IRREMOTE *r = &irr_tmp;
  char     *key, *v, *fv[2];
  uint32    x, seen = 0;

  memset(r, 0, sizeof(IRREMOTE));

  while((key = ir_line(&t, &v)) != 0)
  {
    if(i2cd_streq(key, "NAME"))        i2cd_copy(r->name, v, sizeof(r->name));
    else if(i2cd_streq(key, "SHORT"))  i2cd_copy(r->shortn, v, sizeof(r->shortn));
    else if(i2cd_streq(key, "CAT"))    i2cd_copy(r->cat, v, sizeof(r->cat));
    else if(i2cd_streq(key, "PROTO"))  i2cd_copy(r->proto, v, sizeof(r->proto));
    else if(i2cd_streq(key, "ADDR"))
    {
      if(!i2cd_hexval(v, &x) || (x > 0xFFFF)) ir_seterr(r->err, "bad ADDR", 0);
      r->addr = (uint16)x;
      seen = 1;
    }
    else if(i2cd_streq(key, "KEY"))
    {
      if((xc_fields(v, fv, 2) != 2) || !i2cd_hexval(fv[0], &x) || (x > 0xFFFF)) ir_seterr(r->err, "bad KEY", 0);
      else if(r->nkeys >= IR_MAXKEYS) ir_seterr(r->err, "more than 64 KEY", 0);
      else
      {
        r->kcode[r->nkeys] = (uint16)x;
        i2cd_copy(r->kname[r->nkeys], fv[1], IR_KNAME);
        r->nkeys++;
      }
    }
    else
      ir_seterr(r->err, "unknown key ", key);
  }

  if(!r->name[0])        ir_seterr(r->err, "no NAME", 0);
  else if(!r->proto[0])  ir_seterr(r->err, "no PROTO", 0);
  else if(!seen)         ir_seterr(r->err, "no ADDR", 0);

  if(!r->shortn[0])
    i2cd_copy(r->shortn, r->name, sizeof(r->shortn));
}

//Read the .txt files of a folder: each one parsed and kept in name order (prot: the protocols, else the remotes)
static void ir_read_folder(const char *folder, uint32 prot)
{
  DIR     dir;
  FILINFO fno;
  FIL     fp;
  UINT    br;
  char    path[64];
  uint32  i, k, len, max = prot ? IR_MAXPROTO : IR_MAXREM;
  const char *nm;

  if(f_opendir(&dir, folder) != FR_OK)
    return;

  while(((prot ? irp_n : irr_n) < max) && (f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    if(fno.fattrib & AM_DIR)
      continue;

    for(len = 0; fno.fname[len]; len++);

    if((len < 5) || (len > 30) || !i2cd_streq(&fno.fname[len - 4], ".txt") || i2cd_streq(fno.fname, "README.txt"))
      continue;

    k = 0;
    for(i = 0; folder[i]; i++) path[k++] = folder[i];
    path[k++] = '\\';
    for(i = 0; i < len; i++) path[k++] = fno.fname[i];
    path[k] = 0;

    br = 0;

    if(f_open(&fp, path, FA_READ) == FR_OK)
    {
      if(f_read(&fp, ir_file_buf, sizeof(ir_file_buf) - 1, &br) != FR_OK)
        br = 0;

      f_close(&fp);
    }

    ir_file_buf[br] = 0;

    if(prot)
    {
      ir_parse_proto(ir_file_buf);
      i2cd_copy(irp_tmp.file, fno.fname, sizeof(irp_tmp.file));
      if(br >= (sizeof(ir_file_buf) - 1)) ir_seterr(irp_tmp.err, "file too long", 0);
      if(!irp_tmp.name[0]) i2cd_copy(irp_tmp.name, fno.fname, sizeof(irp_tmp.name));
      nm = irp_tmp.name;

      for(i = 0; i < irp_n; i++)
      {
        for(k = 0; nm[k] && (nm[k] == irp[i].name[k]); k++);
        if((uint8)nm[k] < (uint8)irp[i].name[k]) break;
      }

      for(k = irp_n; k > i; k--)
        irp[k] = irp[k - 1];

      irp[i] = irp_tmp;
      irp_n++;
    }
    else
    {
      ir_parse_remote(ir_file_buf);
      i2cd_copy(irr_tmp.file, fno.fname, sizeof(irr_tmp.file));
      if(br >= (sizeof(ir_file_buf) - 1)) ir_seterr(irr_tmp.err, "file too long", 0);
      if(!irr_tmp.name[0]) i2cd_copy(irr_tmp.name, fno.fname, sizeof(irr_tmp.name));
      nm = irr_tmp.name;

      for(i = 0; i < irr_n; i++)
      {
        for(k = 0; nm[k] && (nm[k] == irr[i].name[k]); k++);
        if((uint8)nm[k] < (uint8)irr[i].name[k]) break;
      }

      for(k = irr_n; k > i; k--)
        irr[k] = irr[k - 1];

      irr[i] = irr_tmp;
      irr_n++;
    }
  }

  f_closedir(&dir);
}

//Two names the same in their first 7 characters (as kept in the settings)
static uint32 ir_same7(const char *a, const char *b)
{
  uint32 i;

  for(i = 0; i < 7; i++)
  {
    if(a[i] != b[i])
      return(0);

    if(!a[i])
      return(1);
  }

  return(1);
}

//The choices kept by their names
static void ir_keep(void)
{
  memset(ir_proto_chosen, 0, sizeof(ir_proto_chosen));
  memset(ir_rem_chosen, 0, sizeof(ir_rem_chosen));

  if((scope_ir_proto >= 2) && ((uint32)(scope_ir_proto - 2) < irp_n))
    i2cd_copy(ir_proto_chosen, irp[scope_ir_proto - 2].name, 8);

  if((scope_ir_rem >= 2) && ((uint32)(scope_ir_rem - 2) < irr_n))
    i2cd_copy(ir_rem_chosen, irr[scope_ir_rem - 2].shortn, 8);
}

//All files read again (when the List opens, at the first decoding); the choices found again by their names
static void ir_files_load(void)
{
  uint32 i;

  irp_n = 0;
  irr_n = 0;
  ir_files_loaded = 1;

  ir_read_folder(IR_PFOLDER, 1);
  ir_read_folder(IR_FOLDER, 0);

  if(scope_ir_proto >= 2)
  {
    scope_ir_proto = 0;

    for(i = 0; i < irp_n; i++)
      if(ir_proto_chosen[0] && ir_same7(irp[i].name, ir_proto_chosen))
        scope_ir_proto = (uint8)(i + 2);
  }

  if(scope_ir_rem >= 2)
  {
    scope_ir_rem = 0;

    for(i = 0; i < irr_n; i++)
      if(ir_rem_chosen[0] && i2cd_streq(irr[i].shortn, ir_rem_chosen))
        scope_ir_rem = (uint8)(i + 2);
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d8: a window to choose from (as the I2C chips): the tabs by the CAT of the items (or one tab), Close at the right
//of their row, the choices 0 and 1 (Auto, Off; "" when not there) at the top of each tab, then the items of the tab
//dragged with the finger. An item with a file error in red with its error, it cannot be taken. Used by the LIN files
//(v1.01d7 linp_* below it in #if 0), the IR protocols and the IR remotes. The choice taken (0, 1, 2 + item), -1 none.
#define TP_TABS     6
#define TP_TAB_W    82
#define TP_MAXN     (XC_MAXCHIPS + IR_MAXREM + 2)

typedef struct
{
  const char *title;
  const char *first[2];                          //the names of the choices 0 and 1 (0: not there)
  uint32      n;                                 //the items
  const char *(*cat)(uint32 i);                  //its tab, 0: one tab for all
  const char *(*name)(uint32 i, char *buf);      //its name (buf of 64)
  const char *(*err)(uint32 i);                  //its file error, 0 none
  const char *tab1;                              //the name of the one tab when cat is 0
  uint32      color;
} TABPICK;

static char   tp_cat[TP_TABS][12];
static uint32 tp_ncat;
static uint8  tp_list[TP_MAXN];
static uint32 tp_n;

static const char *tp_cat_of(const TABPICK *tp, uint32 i)
{
  const char *c = tp->cat ? tp->cat(i) : tp->tab1;

  return((c && c[0]) ? c : "Other");
}

static void tp_tabs(const TABPICK *tp)
{
  uint32 i, k;

  tp_ncat = 0;

  for(i = 0; i < tp->n; i++)
  {
    for(k = 0; (k < tp_ncat) && !i2cd_streq(tp_cat[k], tp_cat_of(tp, i)); k++);

    if((k == tp_ncat) && (tp_ncat < TP_TABS))
      i2cd_copy(tp_cat[tp_ncat++], tp_cat_of(tp, i), sizeof(tp_cat[0]));
  }

  if(!tp_ncat)
    i2cd_copy(tp_cat[tp_ncat++], tp->cat ? "Files" : tp->tab1, sizeof(tp_cat[0]));
}

static void tp_filter(const TABPICK *tp, uint32 tab)
{
  uint32 i;

  tp_n = 0;

  for(i = 0; i < 2; i++)
    if(tp->first[i])
      tp_list[tp_n++] = (uint8)i;

  for(i = 0; (i < tp->n) && (tp_n < TP_MAXN); i++)
    if(i2cd_streq(tp_cat_of(tp, i), tp_cat[tab]))
      tp_list[tp_n++] = (uint8)(i + 2);
}

static void tp_draw(const TABPICK *tp, int32 x, int32 y, int32 w, int32 h, int32 rows, int32 top, uint32 tab, uint32 cur)
{
  int32  r, ry, t, tx, ty = y + 46, y0 = y + 92;
  uint32 c;
  char   nm[64], num[8];
  const char *er;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(x, y, w, h);
  display_set_fg_color(tp->color);
  display_draw_rect(x, y, w, h);

  display_set_font(&font_3);
  display_text(x + 12, y + 12, (int8 *)tp->title);

  for(t = 0; t < (int32)tp_ncat; t++)
  {
    tx = x + 8 + (t * TP_TAB_W);

    display_set_fg_color(((uint32)t == tab) ? ORANGE_COLOR : MIDLEGREY_COLOR);
    display_fill_rounded_rect(tx, ty, TP_TAB_W - 4, 36, 3);
    display_set_fg_color(((uint32)t == tab) ? BLACK_COLOR : WHITE_COLOR);
    display_text(tx + ((TP_TAB_W - 4 - (int32)scope_text_width(tp_cat[t])) / 2), ty + 10, (int8 *)tp_cat[t]);
  }

  tx = x + w - 8 - (TP_TAB_W - 4);
  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(tx, ty, TP_TAB_W - 4, 36, 3);
  display_set_fg_color(0x00E08080);
  display_draw_rounded_rect(tx, ty, TP_TAB_W - 4, 36, 3);
  display_set_fg_color(WHITE_COLOR);
  display_text(tx + ((TP_TAB_W - 4 - (int32)scope_text_width("Close")) / 2), ty + 10, "Close");

  for(r = 0; (r < rows) && ((uint32)(top + r) < tp_n); r++)
  {
    c  = tp_list[top + r];
    ry = y0 + (r * I2CC2_ROW_H);
    er = ((c >= 2) && tp->err) ? tp->err(c - 2) : 0;

    display_set_fg_color((c == cur) ? 0x0040C040 : ((r & 1) ? 0x00303030 : 0x00262626));
    display_fill_rounded_rect(x + 8, ry, w - 16, I2CC2_ROW_H - 4, 3);
    display_set_fg_color((c == cur) ? BLACK_COLOR : er ? RED_COLOR : WHITE_COLOR);

    if(c >= 2)
    {
      i2c_str(scope_print_decimal(num, c - 1, 0, 0), ".", num + 7);
      display_text(x + 20, ry + 12, (int8 *)num);
    }

    if(c < 2)
      display_text(x + 60, ry + 12, (int8 *)tp->first[c]);
    else if(er)
    {
      //"name: file error, what"
      char *q = nm;

      tp->name(c - 2, nm);

      while(*q)
        q++;

      q = i2c_str(q, ": file error, ", nm + 63);
      i2c_str(q, er, nm + 63);
      display_set_font(&font_2);
      display_text(x + 60, ry + 14, (int8 *)nm);
      display_set_font(&font_3);
    }
    else
      display_text(x + 60, ry + 12, (int8 *)tp->name(c - 2, nm));
  }

  if(!tp->n)
  {
    display_set_fg_color(LIGHTGREY1_COLOR);
    display_text(x + 20, y0 + (2 * I2CC2_ROW_H) + 12, "No file in this folder of the SD card");
  }

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(x, y, w + 1, h + 1);
}

static int32 tab_pick(const TABPICK *tp, int32 x, int32 y, int32 w, int32 h, uint32 cur)
{
  int32  rows = (h - 100) / I2CC2_ROW_H, top = 0, maxtop, x0, y0, top0, nt, moved, r, ty = y + 46, y0r = y + 92;
  uint32 i, tab = 0;

  tp_tabs(tp);

  //The tab of the current choice
  if((cur >= 2) && ((cur - 2) < tp->n))
    for(i = 0; i < tp_ncat; i++)
      if(i2cd_streq(tp_cat[i], tp_cat_of(tp, cur - 2)))
        tab = i;

  tp_filter(tp, tab);
  maxtop = ((int32)tp_n > rows) ? ((int32)tp_n - rows) : 0;

  for(i = 0; i < tp_n; i++)
    if(tp_list[i] == cur)
      top = (int32)i - (rows / 2);

  if(top > maxtop) top = maxtop;
  if(top < 0)      top = 0;

  tp_i2c_wait_for_touch_release();
  tp_draw(tp, x, y, w, h, rows, top, tab, cur);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x0 = xtouch;
    y0 = ytouch;

    //Outside or Close
    if((x0 < x) || (x0 > (x + w)) || (y0 < y) || (y0 > (y + h)) ||
       ((y0 >= ty) && (y0 < (ty + 36)) && (x0 >= (x + w - 8 - (TP_TAB_W - 4)))))
    {
      tp_i2c_wait_for_touch_release();
      return(-1);
    }

    //A tab
    if((y0 >= ty) && (y0 < (ty + 36)))
    {
      r = (x0 - (x + 8)) / TP_TAB_W;

      if((x0 >= (x + 8)) && (r >= 0) && (r < (int32)tp_ncat))
      {
        tab = (uint32)r;
        tp_filter(tp, tab);
        top    = 0;
        maxtop = ((int32)tp_n > rows) ? ((int32)tp_n - rows) : 0;
        tp_draw(tp, x, y, w, h, rows, top, tab, cur);
      }

      tp_i2c_wait_for_touch_release();
      continue;
    }

    //Drag moves the rows, a tap without moving takes a row (not one with a file error)
    top0  = top;
    moved = 0;

    while(havetouch)
    {
      if((((int32)ytouch - y0) > 8) || ((y0 - (int32)ytouch) > 8))
        moved = 1;

      nt = top0 + ((y0 - (int32)ytouch) / I2CC2_ROW_H);

      if(nt < 0)      nt = 0;
      if(nt > maxtop) nt = maxtop;

      if(nt != top)
      {
        top = nt;
        tp_draw(tp, x, y, w, h, rows, top, tab, cur);
      }

      tp_i2c_read_status();
    }

    if(!moved && (y0 >= y0r) && ((y0 - y0r) < (rows * I2CC2_ROW_H)))
    {
      r = top + ((y0 - y0r) / I2CC2_ROW_H);

      if((r >= 0) && ((uint32)r < tp_n) && !((tp_list[r] >= 2) && tp->err && tp->err(tp_list[r] - 2)))
        return(tp_list[r]);
    }
  }
}

//The items of the pickers
static const char *tpl_cat(uint32 i)            { return(xc[i].cat); }
static const char *tpl_name(uint32 i, char *b)  { i2c_str(b, xc[i].name, b + 63); return(b); }
//static const char *tpi_pname(uint32 i, char *b) { i2c_str(b, irp[i].name, b + 63); return(b); }     //v1.01d8: not used (ir_pick_window)
static const char *tpi_perr(uint32 i)           { return(irp[i].err[0] ? irp[i].err : 0); }
static const char *tpi_rcat(uint32 i)           { return(irr[i].cat); }
static const char *tpi_rerr(uint32 i)           { return(irr[i].err[0] ? irr[i].err : 0); }

static const char *tpi_rname(uint32 i, char *b)
{
  char *q = i2c_str(b, irr[i].name, b + 63);

  if(!irr[i].err[0])
  {
    q = i2c_str(q, "  (", b + 63);
    q = i2c_str(q, irr[i].proto, b + 63);
    q = i2c_str(q, " ", b + 63);
    q = i2ct_num(q, irr[i].addr, (irr[i].addr > 0xFF) ? 16 : 8, 0);
    i2c_str(q, ")", b + 63);
  }

  return(b);
}

//v1.01d8: the LIN file (as v1.01d7, by tab_pick): 1 when a choice was taken
static uint32 lin_chip_pick(int32 x, int32 y, int32 w, int32 h)
{
  TABPICK tp = { "LIN chip / configuration", { "Auto (version only, LIN 1.x/2.x)", "Off (raw frames)" }, 0, tpl_cat, tpl_name, 0, 0, 0x0000C0C0 };
  int32   c;

  if(xc_loaded != XC_LIN)
    xc_load(XC_LIN);

  tp.n = xc_n;
  c = tab_pick(&tp, x, y, w, h, scope_lin_chip);

  if(c < 0)
    return(0);

  scope_lin_chip = (uint8)c;
  xc_keep(XC_LIN);
  return(1);
}

#if 0     //v1.01d8: one window for both (ir_pick_window)
//v1.01d8: the IR protocol (one tab "Protocols"): 1 when a choice was taken
static uint32 ir_proto_pick(int32 x, int32 y, int32 w, int32 h)
{
  TABPICK tp = { "IR protocol (\\chips\\ir\\protocols)", { "Auto (by the leader)", "Off (mark / space lengths only)" }, 0, 0, tpi_pname, tpi_perr,
                 "Protocols", IR_COLOR };
  int32   c;

  ir_files_load();
  tp.n = irp_n;
  c = tab_pick(&tp, x, y, w, h, scope_ir_proto);

  if(c < 0)
    return(0);

  scope_ir_proto = (uint8)c;
  ir_keep();
  return(1);
}
#endif

#if 0     //v1.01d8: one window for both (ir_pick_window)
//v1.01d8: the IR remote control (tabs by CAT): 1 when a choice was taken
static uint32 ir_remote_pick(int32 x, int32 y, int32 w, int32 h)
{
  TABPICK tp = { "IR remote control (\\ir_remotes)", { "Auto (by the address)", "Off (no key names)" }, 0, tpi_rcat, tpi_rname, tpi_rerr, 0, IR_COLOR };
  int32   c;

  ir_files_load();
  tp.n = irr_n;
  c = tab_pick(&tp, x, y, w, h, scope_ir_rem);

  if(c < 0)
    return(0);

  scope_ir_rem = (uint8)c;
  ir_keep();
  return(1);
}
#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d8: one window over the whole screen for the IR decoder (Dusan): left the protocol (Auto, Off, the files of
//\chips\ir\protocols), right the remote control (its tabs by CAT, Auto, Off, the files of \chips\ir), each part in its
//own frame with a title. A tap takes a row (not one with a file error), a drag moves the list, Close ends. 1 when a
//choice changed
#define IRW_LX      6
#define IRW_LW      276
#define IRW_RX      288
#define IRW_RW      506
#define IRW_GY      56
#define IRW_GH      418
#define IRW_ROW_H   40
#define IRW_LY0     70
#define IRW_LROWS   10
#define IRW_TAB_Y   68
#define IRW_RY0     112
#define IRW_RROWS   9
#define IRW_CLOSE_X 712

static void irw_group(int32 x, int32 y, int32 w, int32 h, const char *title)
{
  int32 tw;

  for(tw = 0; title[tw]; tw++);

  tw *= 8;

  display_set_fg_color(0x00182028);
  display_fill_rounded_rect(x, y, w, h, 4);
  display_set_fg_color(0x00505860);
  display_draw_rounded_rect(x, y, w, h, 4);
  display_set_fg_color(0x00182028);
  display_draw_horz_line(y, x + 10, x + 10 + tw + 7);
  display_set_font(&font_0);
  display_set_fg_color(0x0090A0B0);
  display_text(x + 14, y - 6, (int8 *)title);
}

//One row of a list: the choice c (0 Auto, 1 Off, 2.. a file), cur the chosen one, the text, err a file error
static void irw_row(int32 x, int32 y, int32 w, uint32 r, uint32 c, uint32 cur, const char *text, const char *err)
{
  char t[96], *q;

  display_set_fg_color((c == cur) ? 0x0040C040 : ((r & 1) ? 0x00303030 : 0x00262626));
  display_fill_rounded_rect(x, y, w, IRW_ROW_H - 4, 3);
  display_set_fg_color((c == cur) ? BLACK_COLOR : err ? RED_COLOR : WHITE_COLOR);

  if(err)
  {
    q = i2c_str(t, text, t + 95);
    q = i2c_str(q, ": file error, ", t + 95);
    i2c_str(q, err, t + 95);
    display_set_font(&font_2);
    display_text(x + 10, y + 11, (int8 *)t);
  }
  else
  {
    display_set_font(&font_3);
    display_text(x + 10, y + 10, (int8 *)text);
  }
}

static void irw_draw(int32 ltop, int32 rtop, uint32 tab)
{
  TABPICK tp = { "", { "Auto (by the address)", "Off (no key names)" }, 0, tpi_rcat, tpi_rname, tpi_rerr, 0, IR_COLOR };
  char    nm[64];
  uint32  r, c, n = irp_n + 2;
  int32   t, tx;

  tp.n = irr_n;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(0, 0, 800, 480);
  display_set_fg_color(IR_COLOR);
  display_draw_rect(0, 0, 800, 480);

  display_set_font(&font_3);
  display_text(16, 16, "IR decoder: protocol and remote control");

  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(IRW_CLOSE_X, 6, 80, 36, 3);
  display_set_fg_color(0x00E08080);
  display_draw_rounded_rect(IRW_CLOSE_X, 6, 80, 36, 3);
  display_set_fg_color(WHITE_COLOR);
  display_text(IRW_CLOSE_X + ((80 - (int32)scope_text_width("Close")) / 2), 16, "Close");

  //Left: the protocols
  irw_group(IRW_LX, IRW_GY, IRW_LW, IRW_GH, "Protocol (\\chips\\ir\\protocols)");

  for(r = 0; (r < IRW_LROWS) && ((ltop + r) < n); r++)
  {
    c = ltop + r;
    irw_row(IRW_LX + 8, IRW_LY0 + (int32)(r * IRW_ROW_H), IRW_LW - 16, r, c, scope_ir_proto,
            (c == 0) ? "Auto (by the leader)" : (c == 1) ? "Off (lengths only)" : irp[c - 2].name, (c >= 2) ? tpi_perr(c - 2) : 0);
  }

  if(!irp_n)
  {
    display_set_font(&font_2);
    display_set_fg_color(RED_COLOR);
    display_text(IRW_LX + 12, IRW_LY0 + (2 * IRW_ROW_H) + 12, "No protocol file in \\chips\\ir\\protocols");
  }

  //Right: the remote controls, their tabs
  irw_group(IRW_RX, IRW_GY, IRW_RW, IRW_GH, "IR remote control (\\ir_remotes)");
  tp_tabs(&tp);

  if(tab >= tp_ncat)
    tab = 0;

  tp_filter(&tp, tab);
  display_set_font(&font_3);

  for(t = 0; t < (int32)tp_ncat; t++)
  {
    tx = IRW_RX + 8 + (t * TP_TAB_W);

    display_set_fg_color(((uint32)t == tab) ? ORANGE_COLOR : MIDLEGREY_COLOR);
    display_fill_rounded_rect(tx, IRW_TAB_Y, TP_TAB_W - 4, 34, 3);
    display_set_fg_color(((uint32)t == tab) ? BLACK_COLOR : WHITE_COLOR);
    display_text(tx + ((TP_TAB_W - 4 - (int32)scope_text_width(tp_cat[t])) / 2), IRW_TAB_Y + 9, (int8 *)tp_cat[t]);
  }

  for(r = 0; (r < IRW_RROWS) && ((rtop + r) < tp_n); r++)
  {
    c = tp_list[rtop + r];

    if(c < 2)
      irw_row(IRW_RX + 8, IRW_RY0 + (int32)(r * IRW_ROW_H), IRW_RW - 16, r, c, scope_ir_rem, tp.first[c], 0);
    else
      irw_row(IRW_RX + 8, IRW_RY0 + (int32)(r * IRW_ROW_H), IRW_RW - 16, r, c, scope_ir_rem, tpi_rname(c - 2, nm), tpi_rerr(c - 2));
  }

  if(!irr_n)
  {
    display_set_font(&font_2);
    display_set_fg_color(LIGHTGREY1_COLOR);
    display_text(IRW_RX + 12, IRW_RY0 + (2 * IRW_ROW_H) + 12, "No remote control file in \\ir_remotes");
  }

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

static uint32 ir_pick_window(void)
{
  TABPICK tp = { "", { "Auto (by the address)", "Off (no key names)" }, 0, tpi_rcat, tpi_rname, tpi_rerr, 0, IR_COLOR };
  int32   ltop = 0, rtop = 0, x0, y0, top0, nt, moved, r, maxl, maxr, *top, rowy, rowsn;
  uint32  tab = 0, i, changed = 0, right, c;
  uint8   p0 = scope_ir_proto, r0 = scope_ir_rem;

  ir_files_load();
  tp.n = irr_n;
  tp_tabs(&tp);

  //The tab of the chosen remote, the chosen rows in view
  if((scope_ir_rem >= 2) && ((uint32)(scope_ir_rem - 2) < irr_n))
    for(i = 0; i < tp_ncat; i++)
      if(i2cd_streq(tp_cat[i], tp_cat_of(&tp, scope_ir_rem - 2)))
        tab = i;

  tp_filter(&tp, tab);
  maxl = ((int32)(irp_n + 2) > IRW_LROWS) ? ((int32)(irp_n + 2) - IRW_LROWS) : 0;
  maxr = ((int32)tp_n > IRW_RROWS) ? ((int32)tp_n - IRW_RROWS) : 0;
  ltop = (int32)scope_ir_proto - (IRW_LROWS / 2);

  for(i = 0; i < tp_n; i++)
    if(tp_list[i] == scope_ir_rem)
      rtop = (int32)i - (IRW_RROWS / 2);

  if(ltop > maxl) ltop = maxl;
  if(ltop < 0)    ltop = 0;
  if(rtop > maxr) rtop = maxr;
  if(rtop < 0)    rtop = 0;

  tp_i2c_wait_for_touch_release();
  irw_draw(ltop, rtop, tab);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x0 = xtouch;
    y0 = ytouch;

    //Close
    if((x0 >= IRW_CLOSE_X) && (y0 < 46))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    //A tab of the remotes
    if((x0 >= (IRW_RX + 8)) && (y0 >= IRW_TAB_Y) && (y0 < (IRW_TAB_Y + 34)))
    {
      r = (x0 - (IRW_RX + 8)) / TP_TAB_W;

      if((r >= 0) && (r < (int32)tp_ncat))
      {
        tab  = (uint32)r;
        tp_filter(&tp, tab);
        rtop = 0;
        maxr = ((int32)tp_n > IRW_RROWS) ? ((int32)tp_n - IRW_RROWS) : 0;
        irw_draw(ltop, rtop, tab);
      }

      tp_i2c_wait_for_touch_release();
      continue;
    }

    //Which list
    right = (x0 >= IRW_RX);

    if(right)
    {
      top = &rtop; rowy = IRW_RY0; rowsn = IRW_RROWS;
    }
    else
    {
      top = &ltop; rowy = IRW_LY0; rowsn = IRW_LROWS;
    }

    if((y0 < rowy) || (y0 >= (rowy + (rowsn * IRW_ROW_H))))
    {
      tp_i2c_wait_for_touch_release();
      continue;
    }

    //Drag moves the list, a tap without moving takes a row
    top0  = *top;
    moved = 0;

    while(havetouch)
    {
      if((((int32)ytouch - y0) > 8) || ((y0 - (int32)ytouch) > 8))
        moved = 1;

      nt = top0 + ((y0 - (int32)ytouch) / IRW_ROW_H);

      if(nt < 0)                        nt = 0;
      if(nt > (right ? maxr : maxl))    nt = right ? maxr : maxl;

      if(nt != *top)
      {
        *top = nt;
        irw_draw(ltop, rtop, tab);
      }

      tp_i2c_read_status();
    }

    if(moved)
      continue;

    r = *top + ((y0 - rowy) / IRW_ROW_H);

    if(right)
    {
      if((r >= 0) && ((uint32)r < tp_n))
      {
        c = tp_list[r];

        if((c < 2) || !tpi_rerr(c - 2))
          scope_ir_rem = (uint8)c;
      }
    }
    else if((r >= 0) && ((uint32)r < (irp_n + 2)) && ((r < 2) || !tpi_perr(r - 2)))
      scope_ir_proto = (uint8)r;

    irw_draw(ltop, rtop, tab);
  }

  ir_keep();
  changed = (scope_ir_proto != p0) || (scope_ir_rem != r0);
  return(changed);
}

//The short names of the choices for the buttons
static const char *ir_proto_short(void)
{
  return((scope_ir_proto == 0) ? "Auto" : (scope_ir_proto == 1) ? "Off" : ir_pname(scope_ir_proto));
}

static const char *ir_rem_short(void);

#if 0     //v1.01d8: one IR button (Dusan)
//v1.01d8: the IR buttons of the List in the place of Chip: Proto (y 154) and Remote (y 181), 24 px each, in font_2;
//active 1 / 2: that one touched
static void i2ct_irbuttons(uint32 active)
{
  static const int32 yy[2] = { 154, 181 };
  char   t[24];
  uint32 k;

  for(k = 0; k < 2; k++)
  {
    display_set_fg_color((active == (k + 1)) ? ORANGE_COLOR : I2CT_PB_FILL);
    display_fill_rounded_rect(I2CT_PB_X, yy[k], I2CT_PB_W, 24, 3);
    display_set_fg_color((active == (k + 1)) ? ORANGE_COLOR : IR_COLOR);
    display_draw_rounded_rect(I2CT_PB_X, yy[k], I2CT_PB_W, 24, 3);
    i2c_str(i2c_str(t, k ? "R " : "P ", t + 23), k ? ir_rem_short() : ir_proto_short(), t + 23);
    display_set_font(&font_2);
    display_set_fg_color((active == (k + 1)) ? BLACK_COLOR : WHITE_COLOR);
    display_text(I2CT_PB_X + (I2CT_PB_W / 2) - ((int32)scope_text_width(t) / 2), yy[k] + 5, (int8 *)t);
  }

  display_set_font(&font_0);
}
#endif

static const char *ir_rem_short(void)
{
  if(scope_ir_rem == 0) return("Auto");
  if(scope_ir_rem == 1) return("Off");
  if((uint32)(scope_ir_rem - 2) < irr_n) return(irr[scope_ir_rem - 2].shortn);
  return(ir_rem_chosen[0] ? ir_rem_chosen : "?");
}

//The chosen chips' names in the settings (DEC_XCNAME_OFFSET: 1-Wire 4 words, SPI 4 words)
void scope_xc_names_save(uint16 *p)
{
  uint32 k, i;

  for(k = 0; k < 2; k++)
    for(i = 0; i < 4; i++)
      p[(k * 4) + i] = (uint16)((uint8)xc_chosen[k][i * 2] | ((uint8)xc_chosen[k][(i * 2) + 1] << 8));
}

void scope_xc_names_load(const uint16 *p)
{
  uint32 k, i;

  for(k = 0; k < 2; k++)
  {
    for(i = 0; i < 4; i++)
    {
      xc_chosen[k][i * 2]       = (char)(p[(k * 4) + i] & 0xFF);
      xc_chosen[k][(i * 2) + 1] = (char)(p[(k * 4) + i] >> 8);
    }

    xc_chosen[k][7] = 0;
  }

  //Not loaded yet: Auto (1-Wire) / Off (SPI) until the List finds the names
  scope_ow_chip  = 0;
  scope_spi_chip = 0;
}

//v1.01c8: the chosen CAN chip file by its SHORT name in 4 settings words (DEC_CANNAME_OFFSET)
void scope_can_name_save(uint16 *p)
{
  uint32 i;

  for(i = 0; i < 4; i++)
    p[i] = (uint16)((uint8)xc_chosen[XC_CAN][i * 2] | ((uint8)xc_chosen[XC_CAN][(i * 2) + 1] << 8));
}

void scope_can_name_load(const uint16 *p)
{
  uint32 i;

  for(i = 0; i < 4; i++)
  {
    xc_chosen[XC_CAN][i * 2]       = (char)(p[i] & 0xFF);
    xc_chosen[XC_CAN][(i * 2) + 1] = (char)(p[i] >> 8);
  }

  xc_chosen[XC_CAN][7] = 0;
  scope_can_chip = 0;     //Off until the List finds the name
}

//v1.01c8: the CAN settings in a word (DEC_CAN_OFFSET): bits 3..0 the bit rate index + 1 (0 in older settings: 500 k),
//bit 4 Inv (CAN_H), bits 6..5 the trigger (0 off, 1 error, 2 ID); the trigger ID in two words (low 16 bits; high 13 bits
//and bit 15 extended)
uint16 scope_can_settings_word(void)
{
  return((uint16)(((scope_can_baud % CAN_BAUDS) + 1) | (scope_can_inv ? 0x10 : 0) | ((scope_can_trig % 3) << 5)));
}

void scope_can_settings_set(uint16 w, uint16 idlo, uint16 idhi)
{
  uint32 b = w & 15;

  scope_can_baud    = (b && (b <= CAN_BAUDS)) ? (uint8)(b - 1) : 7;
  scope_can_inv     = (w & 0x10) ? 1 : 0;
  scope_can_trig    = (uint8)(((w >> 5) & 3) % 3);
  scope_can_trig_id = ((uint32)(idhi & 0x1FFF) << 16) | idlo | ((idhi & 0x8000) ? 0x80000000 : 0);

  if(!w && !idlo && !idhi)
    scope_can_trig_id = 0x7DF;
}

//v1.01c9: word 243 (DEC_EXT_OFFSET): bits 3..0 the CAN FD data rate index + 1 (0 in older settings: 2 Mbit/s),
//bit 4 DMX Inv
uint16 scope_dec_ext_word(void)
{
  return((uint16)(((scope_can_dbaud % CAN_DBAUDS) + 1) | (scope_dmx_inv ? 0x10 : 0)));
}

void scope_dec_ext_set(uint16 w)
{
  uint32 b = w & 15;

  scope_can_dbaud = (b && (b <= CAN_DBAUDS)) ? (uint8)(b - 1) : 1;
  scope_dmx_inv   = (w & 0x10) ? 1 : 0;
}

uint16 scope_can_trig_word(uint32 hi)
{
  return(hi ? (uint16)(((scope_can_trig_id >> 16) & 0x1FFF) | ((scope_can_trig_id & 0x80000000) ? 0x8000 : 0)) : (uint16)scope_can_trig_id);
}

//v1.01c9: the Info of the DMX rows: BREAK and MAB in us and the slots of the packet; the kind of the start code; with
//a fixture of \chips\dmx its channels from its start address (CH= names)
static void dmx_annotate(void)
{
  const XCCHIP *c = 0;
  const I2CEVENT *ev;
  uint32 e, k, sr = scopesettings.samplerate, start, off, nmax = 0;
  double uspers;
  char  *p, *end;

  if(scope_dec_proto != DEC_DMX)
    return;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  uspers = 1000000.0 / (double)sample_rate[sr];

  if((xc_loaded == XC_DMX) && (scope_dmx_chip >= 1) && ((uint32)(scope_dmx_chip - 1) < xc_n))
  {
    c = &xc[scope_dmx_chip - 1];

    for(k = 0; k < c->ncmd; k++)
      if(c->cmd[k].id > nmax)
        nmax = c->cmd[k].id;
  }

  start = (c && c->start) ? c->start : 1;

  for(e = 0; e < i2c_nev; e++)
  {
    ev  = &i2c_ev[e];
    p   = i2ct_info[e];
    end = &i2ct_info[e][I2C_INFO_LEN - 1];
    *p  = 0;

    if(ev->type == DEC_EV_DMXBREAK)
    {
      uint32 ns = 0;

      for(k = e + 1; (k < i2c_nev) && (i2c_ev[k].type == DEC_EV_DMXSLOT); k++)
        ns++;

      p = i2c_str(p, "BREAK ", end);
      p = scope_print_decimal(p, (int32)((double)ev->v16 * uspers + 0.5), 0, 0);
      p = i2c_str(p, " us, MAB ", end);
      p = scope_print_decimal(p, (int32)((double)ev->chk * uspers + 0.5), 0, 0);
      p = i2c_str(p, " us, ", end);
      p = scope_print_decimal(p, (int32)ns, 0, 0);
      i2c_str(p, (k < i2c_nev) ? " slots" : " slots (to the end)", end);
      continue;
    }

    if(ev->type != DEC_EV_DMXSLOT)
      continue;

    if(ev->v16 == 0)
    {
      i2c_str(p, (ev->value == 0x00) ? "Dimmer data" : (ev->value == 0xCC) ? "RDM" : (ev->value == 0x17) ? "Text packet" :
                 (ev->value == 0xCF) ? "System information" : "Alternate start code", end);
      continue;
    }

    if(!c || (ev->v16 < start))
      continue;

    off = ev->v16 - start + 1;

    if(off > nmax)
      continue;

    p = i2c_str(p, c->shortn, end);
    p = i2c_str(p, " ", end);
    p = scope_print_decimal(p, (int32)off, 0, 0);

    for(k = 0; k < c->ncmd; k++)
    {
      if(c->cmd[k].id == off)
      {
        p = i2c_str(p, ": ", end);
        i2c_str(p, c->cmd[k].name, end);
        break;
      }
    }
  }
}

//v1.01d2: the Info of the LIN rows from the chosen file of \chips\lin: on the PID the name of the frame (ID= lines),
//on a data byte the values (DATA= lines, bits by shift / mask) that end in it
static void lin_annotate(void)
{
  static uint8 b[16];
  const XCCHIP *c = 0;
  const I2CEVENT *ev;
  uint32 e, k, nd = 0, id = 0x100;
  char  *p, *end;

  if(scope_dec_proto != DEC_LIN)
    return;

  //if((xc_loaded == XC_LIN) && (scope_lin_chip >= 1) && ((uint32)(scope_lin_chip - 1) < xc_n))
  //  c = &xc[scope_lin_chip - 1];
  //v1.01d7: 0 Auto, 1 Off, 2.. the files
  if((xc_loaded == XC_LIN) && (scope_lin_chip >= 2) && ((uint32)(scope_lin_chip - 2) < xc_n))
    c = &xc[scope_lin_chip - 2];

  for(e = 0; e < i2c_nev; e++)
  {
    ev  = &i2c_ev[e];
    p   = i2ct_info[e];
    end = &i2ct_info[e][I2C_INFO_LEN - 1];
    *p  = 0;

    if(ev->type == DEC_EV_LINBREAK)
    {
      id = 0x100;
      nd = 0;
      continue;
    }

    if(!c || (ev->type != DEC_EV_LINBYTE))
      continue;

    if(ev->addr == 1)
    {
      id = ev->value & 0x3F;
      nd = 0;

      for(k = 0; k < c->ncmd; k++)
      {
        if(c->cmd[k].id == id)
        {
          i2c_str(p, c->cmd[k].name, end);
          break;
        }
      }

      continue;
    }

    if((ev->addr == 2) && (id < 0x100) && (nd < sizeof(b)))
    {
      b[nd] = ev->value;
      xc_lin_info(p, end, c, id, b, nd);
      nd++;
    }
  }
}

//v1.01d2: the Info of the WS2812 rows: the RESET's length in us and the LEDs of the frame after it; an LED: R G B (W),
//or the bits got when the frame ended inside it
static void ws_annotate(void)
{
  const I2CEVENT *ev;
  uint32 e, k, sr = scopesettings.samplerate, rgb, w, nl;
  double uspers;
  char  *p, *end;

  if(scope_dec_proto != DEC_WS)
    return;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  uspers = 1000000.0 / (double)sample_rate[sr];

  for(e = 0; e < i2c_nev; e++)
  {
    ev  = &i2c_ev[e];
    p   = i2ct_info[e];
    end = &i2ct_info[e][I2C_INFO_LEN - 1];
    *p  = 0;

    if(ev->type == DEC_EV_WSRESET)
    {
      for(k = e + 1, nl = 0; (k < i2c_nev) && (i2c_ev[k].type == DEC_EV_WSLED); k++)
        nl++;

      p = i2c_str(p, "Latch ", end);
      p = scope_print_decimal(p, (int32)((double)ev->v16 * uspers + 0.5), 0, 0);
      p = i2c_str(p, (ev->v16 == 0xFFFF) ? "+ us" : " us", end);

      if(ev->flags & WS_FL_SHORT)
        p = i2c_str(p, " (< 50)", end);

      p = i2c_str(p, ", then ", end);
      p = scope_print_decimal(p, (int32)nl, 0, 0);
      i2c_str(p, (nl == 1) ? " LED" : " LEDs", end);
      continue;
    }

    if(ev->type != DEC_EV_WSLED)
      continue;

    if(ev->flags & WS_FL_PART)
    {
      p = scope_print_decimal(p, ev->line, 0, 0);
      i2c_str(p, (scope_ws_order == 2) ? " of 32 bits" : " of 24 bits", end);
      continue;
    }

    ws_rgbw(ev, &rgb, &w);
    p = scope_print_decimal(i2c_str(p, "R ", end), (int32)(rgb >> 16), 0, 0);
    p = scope_print_decimal(i2c_str(p, " G ", end), (int32)((rgb >> 8) & 0xFF), 0, 0);
    p = scope_print_decimal(i2c_str(p, " B ", end), (int32)(rgb & 0xFF), 0, 0);

    if(scope_ws_order == 2)
      scope_print_decimal(i2c_str(p, " W ", end), (int32)w, 0, 0);
  }
}

//v1.01c8: the Info of the CAN rows: the name of the ID and the values of its data from the chosen file of \chips\can
//(ID= / DATA= lines), the right CRC when it is wrong, the kind of an error
static void can_annotate(void)
{
  //static uint8 b[8];
  static uint8 b[64];     //v1.01c9: CAN FD up to 64 bytes
  const XCCHIP *c = 0;
  const I2CEVENT *ev;
  uint32 e, nd = 0, id = 0, k;
  char  *p, *end;

  if(scope_dec_proto != DEC_CAN)
    return;

  if((xc_loaded == XC_CAN) && (scope_can_chip >= 1) && ((uint32)(scope_can_chip - 1) < xc_n))
    c = &xc[scope_can_chip - 1];

  for(e = 0; e < i2c_nev; e++)
  {
    ev  = &i2c_ev[e];
    p   = i2ct_info[e];
    end = &i2ct_info[e][I2C_INFO_LEN - 1];
    *p  = 0;

    if(ev->type != DEC_EV_CANFIELD)
      continue;

    switch(ev->addr)
    {
      case CAN_F_ID:
        id = can_ev_id(ev) | ((ev->flags & CAN_FL_EXT) ? 0x80000000 : 0);
        nd = 0;

        for(k = 0; c && (k < c->ncmd); k++)
        {
          if(c->cmd[k].id == id)
          {
            i2c_str(p, c->cmd[k].name, end);
            break;
          }
        }
        break;

      case CAN_F_DATA:
        if(nd < sizeof(b))
        {
          b[nd] = ev->value;

          if(c)
          {
            can_ann_id = id;
            xc_data_info(p, end, c, XC_CMD_CAN, b, nd);
          }
        }

        nd++;
        break;

      case CAN_F_CRC:
#if 0     //v1.01c9: the CRC of 15, 17 or 21 bits, the stuff count of FD
        if(ev->flags & CAN_FL_CRC)
        {
          p = i2c_str(p, "should be ", end);
          i2ct_num(p, ev->chk, 16, scope_i2c_fmt_data);
        }
#endif
        p = i2c_str(p, (ev->a10 == 21) ? "CRC21 " : (ev->a10 == 17) ? "CRC17 " : "", end);

        if(ev->flags & CAN_FL_CRC)
        {
          char t[24];

          p = i2c_str(p, "should be ", end);
          can_crc_text(t, ev, 1);
          p = i2c_str(p, t, end);
        }

        if(ev->value & 1)
          i2c_str(p, " stuff count wrong", end);
        break;

      //v1.01c9: the FD bits
      case CAN_F_DLC:
        if(ev->a10 & CAN_FD_FDF)
        {
          p = i2c_str(p, "CAN FD", end);
          p = i2c_str(p, (ev->a10 & CAN_FD_BRS) ? ", BRS (data rate)" : ", no BRS", end);
          i2c_str(p, (ev->a10 & CAN_FD_ESI) ? ", ESI (error passive)" : "", end);
        }
        break;

      case CAN_F_ACK:
        if(ev->flags & CAN_FL_FORM)
          p = i2c_str(p, "Delimiter / EOF not recessive ", end);

        if(ev->flags & CAN_FL_NOACK)
          i2c_str(p, "No node acknowledged", end);
        break;

      case CAN_F_ERR:
        //i2c_str(p, (ev->flags & CAN_FL_STUFF) ? "6 equal bits (stuff error / error frame)" : "Frame broken off", end);
        i2c_str(p, (ev->flags & CAN_FL_STUFF) ? "6 equal bits (stuff error / error frame)" :
                   (ev->value == 2) ? "FD data phase: fewer than 3 samples per bit" : "Frame broken off", end);     //v1.01c9
        break;
    }
  }
}

//v1.01b4: the Dallas / Maxim CRC8 (x^8 + x^5 + x^4 + 1, LSB first) of n bytes of the events from e
static uint32 ow_crc8(uint32 e, uint32 n)
{
  uint32 crc = 0, b, k;

  for(; n; n--, e++)
  {
    b = i2c_ev[e].value;

    for(k = 0; k < 8; k++)
    {
      uint32 mix = (crc ^ b) & 1;

      crc >>= 1;
      if(mix) crc ^= 0x8C;
      b >>= 1;
    }
  }

  return(crc);
}

//v1.01b4: the CRC byte at e checked against the n bytes before it: flags bit 1 wrong, bit 2 right; chk the right one
static void ow_crc_check(uint32 e, uint32 n)
{
  uint32 k;

  if(e < n)
    return;

  for(k = e - n; k < e; k++)
    if(i2c_ev[k].type != DEC_EV_OWBYTE)
      return;

  i2c_ev[e].chk    = (uint16)ow_crc8(e - n, n);
  i2c_ev[e].flags |= (i2c_ev[e].chk == i2c_ev[e].value) ? 4 : 2;
}

static void ow_annotate(void)
{
  static const uint8 romcode[8] = { 0x33, 0x55, 0xCC, 0xF0, 0xEC, 0x3C, 0x69, 0xA5 };
  static const char *const romname[8] =
  {
    "Read ROM", "Match ROM", "Skip ROM", "Search ROM", "Alarm search", "Overdrive skip", "Overdrive match", "Resume"
  };
  uint32 e, k, n = 0, state = 0, rom = 0, x;
  char  *p, *end;
  //v1.01c2: the chip of \ow_chips (by the family code of the ROM, or the chosen one) and the bytes of its command
  static uint8 b[64];
  const XCCHIP *c = 0, *last = 0;
  int32  cmd = -1, i;

  if(scope_dec_proto != DEC_1WIRE)
    return;

  if((scope_ow_chip >= 2) && ((uint32)(scope_ow_chip - 2) < xc_n))
    last = &xc[scope_ow_chip - 2];

  for(e = 0; e < i2c_nev; e++)
  {
    p   = i2ct_info[e];
    end = &i2ct_info[e][I2C_INFO_LEN - 1];
    *p  = 0;

    if(i2c_ev[e].type == DEC_EV_OWRESET)
    {
      state = 1;
      n = 0;
      cmd = -1;     //v1.01c2: no function command yet
      continue;
    }

    if(i2c_ev[e].type != DEC_EV_OWBYTE)
      continue;

    x = i2c_ev[e].value;

    if(state == 1)
    {
      //The ROM command
      const char *nm = "?";

      for(k = 0; k < 8; k++)
        if(x == romcode[k])
          nm = romname[k];

      i2c_str(p, nm, end);
      rom   = x;
      state = ((x == 0x33) || (x == 0x55) || (x == 0x69)) ? 2 : ((x == 0xF0) || (x == 0xEC)) ? 4 : 3;
      n = 0;

      //v1.01c2: Skip ROM / Resume: the chosen chip, else the last one seen by its family code
      c = (scope_ow_chip == 1) ? 0 : last;
    }
    else if(state == 2)
    {
      //The ROM code
      p = i2c_str(p, (n == 0) ? " Family" : (n == 7) ? " ROM CRC" : " Serial ", end);

      //v1.01c2: the chip of the family code (Auto), its short name after "Family"
      if(n == 0)
      {
        if(scope_ow_chip == 0)
        {
          i = xc_for_family(x);
          c = (i >= 0) ? &xc[i] : 0;

          if(c)
            last = c;
        }

        if(c)
        {
          p = i2c_str(p, " ", end);
          p = i2c_str(p, c->shortn, end);
        }
      }

      if((n > 0) && (n < 7))
      {
        *p++ = '1' + (n - 1);
        *p = 0;
      }

      if(n == 7)
        ow_crc_check(e, 7);     //v1.01b4

      if(++n == 8)
        state = (rom == 0x33) ? 5 : 3;
    }
    else if(state == 3)
    {
      //The function command (DS18B20 / DS1820 names)
      const char *nm = (x == 0x44) ? "Convert T" : (x == 0xBE) ? "Read scratchpad" : (x == 0x4E) ? "Write scratchpad" :
                       (x == 0x48) ? "Copy scratchpad" : (x == 0xB8) ? "Recall E2" : (x == 0xB4) ? "Read power" : "Function";
      const XCCMD *cm = xc_cmd(c, x);     //v1.01c2: the name from the chip's file

      i2c_str(p, cm ? cm->name : nm, end);
      //state = (x == 0xBE) ? 6 : 5;     //v1.01b4: Read scratchpad: 8 bytes and their CRC
      //v1.01c2: the 9 byte scratchpad with CRC only for the thermometers (or when no chip is known)
      state = ((x == 0xBE) && (!c || (c->family == 0x28) || (c->family == 0x10) || (c->family == 0x22) || (c->family == 0x3B) || (c->family == 0x42))) ? 6 : 5;
      cmd   = (int32)x;
      n = 0;
    }
    else if(state == 6)
    {
      //v1.01c2: the values of the chip's file
      if((n < 8) && c)
      {
        b[n] = (uint8)x;
        p = i2c_str(p, " ", end);
        xc_data_info(p, end, c, cmd, b, n);
      }
      else
        i2c_str(p, (n == 8) ? " Scratchpad CRC" : " Data", end);

      if(n == 8)
      {
        ow_crc_check(e, 8);
        state = 5;
      }

      n++;
    }
#if 0     //v1.01c6: the search is decoded into the ROM found (ow_decode), below
    else if(state == 4)
      i2c_str(p, " (search bits)", end);
#endif
    else if((state == 4) && (i2c_ev[e].flags & 0x08))
    {
      //v1.01c6: the bytes of the ROM found by Search ROM / Alarm search; on the last one the whole ROM, its CRC and the
      //chip of the family code (\chips\ow)
      p = i2c_str(p, (n == 0) ? " Family" : (n == 7) ? " ROM CRC" : " Serial ", end);

      if((n > 0) && (n < 7))
      {
        *p++ = '1' + (n - 1);
        *p = 0;
      }

      if(i2c_ev[e].flags & 0x10)
        p = i2c_str(p, " (no answer)", end);

      if(n == 7)
      {
        const char *hx = "0123456789ABCDEF";
        uint32 j;

        ow_crc_check(e, 7);

        //The whole ROM as family-serial (serial bytes 6 .. 1, as on the chip's label)
        p = i2ct_info[e];
        p = i2c_str(p, "ROM found ", end);

        if(p < (end - 16))
        {
          x = i2c_ev[e - 7].value;
          *p++ = hx[x >> 4];
          *p++ = hx[x & 15];
          *p++ = '-';

          for(j = 6; j >= 1; j--)
          {
            x = i2c_ev[e - 7 + j].value;
            *p++ = hx[x >> 4];
            *p++ = hx[x & 15];
          }

          *p = 0;
        }

        i = xc_for_family(i2c_ev[e - 7].value);

        if(i >= 0)
        {
          p = i2c_str(p, " ", end);
          p = i2c_str(p, xc[i].shortn, end);
        }

        i2c_str(p, (i2c_ev[e].flags & 4) ? " CRC OK" : " CRC BAD", end);
      }

      if(++n == 8)
        state = 5;
    }
    else if(state == 4)
      i2c_str(p, " (search bits)", end);
    else if(c && (cmd >= 0))
    {
      //v1.01c2: the values of the chip's file
      if(n < sizeof(b))
      {
        b[n] = (uint8)x;
        p = i2c_str(p, " ", end);
        xc_data_info(p, end, c, cmd, b, n);
      }

      n++;
    }
    else
      i2c_str(p, " Data", end);
  }
}

#if 0     //v1.01b5: Close is i2ct_close_button
static void i2ct_button(int32 x, int32 y, int32 w, const char *text)
{
  display_set_fg_color(MIDLEGREY_COLOR);
  display_fill_rounded_rect(x, y, w, 40, 3);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rounded_rect(x, y, w, 40, 3);
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_3);
  //display_text(x + 10, y + 12, (int8 *)text);
  //v1.01b3: centred
  display_text(x + ((w - (int32)scope_text_width(text)) / 2), y + 12, (int8 *)text);
}
#endif

#define DEC_FILT_ALL    0     //v1.01b6: the List's filter
#define DEC_FILT_ERR    1
#define DEC_FILT_TX     2
#define DEC_FILT_RX     3
#define DEC_FILT_ADDR   4

static uint8  i2ct_filter = DEC_FILT_ALL;
static uint8  i2ct_filter_addr = 0;
#define DEC_FILT_CANID  5     //v1.01c8: the rows of the CAN frames with one ID
#define DEC_FILT_DMXCH  6     //v1.01c9: one DMX channel (and the BREAK rows), the channel in i2ct_filter_id
#define DEC_FILT_KEY    7     //v1.01e0: the frames with one LIN ID, IR protocol + address, SPI first word, 1-Wire ROM command
static uint8 i2ct_filter_kproto = 0;     //v1.01e0: the protocol of that key
static uint32 i2ct_filter_id = 0;          //v1.01c8: that ID (bit 31 extended)
static const char *i2ct_filter_name(char *t);

//#define DEC_ERR_COLOR  YELLOW_COLOR     //v1.01b9: errors / NACK in the List (red disturbed)
#define DEC_ERR_COLOR  RED_COLOR        //v1.01c0: real errors may be red; the normal NACK is yellow

static int32  i2ct_mark = -1;               //v1.01b4: the row found by Next, -1 none
static int32  i2ct_mark2 = -1;              //v1.01b8: the second row tapped (time from i2ct_mark), -1 none
static uint32 dec_stat_err = 0;             //v1.01b8: NACK / errors in the record
static uint32 dec_stat_real = 0;            //v1.01c0: of them not the normal NACK at the end of a read
static uint32 dec_stat_baud = 0;            //v1.01b8: UART / LIN rate measured from the record, 0 none
static char   i2ct_status[48];              //v1.01b4: Saved ... / Save failed, in the title row

//v1.01b4: the PID of the LIN frame of the event ev (the PID byte before it), 0 none
static uint32 lin_frame_pid(const I2CEVENT *ev)
{
  int32 e = (int32)(ev - i2c_ev);

  for(e--; e >= 0; e--)
  {
    if(i2c_ev[e].type != DEC_EV_LINBYTE)
      break;

    if(i2c_ev[e].addr == 1)
      return(i2c_ev[e].value);
  }

  return(0);
}

//v1.01b4: the Info text of a LIN checksum, t of 48 characters: right: which sum (LIN 1.x classic, 2.x enhanced);
//wrong: the right one for the chosen version (Auto: both)
static void lin_check_text(char *t, const I2CEVENT *ev)
{
  char  *q, *end = t + 47;
  uint32 w;

  if(!(ev->flags & 16))
  {
    i2c_str(t, (ev->a10 == 2) ? "enhanced (LIN 2.x)" : "classic (LIN 1.x)", end);
    return;
  }

  w = lin_sum_want(lin_frame_pid(ev));

  if(w)
  {
    q = i2c_str(t, "should be ", end);
    i2ct_num(q, (w == 1) ? (ev->chk & 0xFF) : (ev->chk >> 8), 8, scope_i2c_fmt_data);
    return;
  }

  q = i2c_str(t, "1.x: ", end);
  q = i2ct_num(q, ev->chk & 0xFF, 8, scope_i2c_fmt_data);
  q = i2c_str(q, ", 2.x: ", end);
  i2ct_num(q, ev->chk >> 8, 8, scope_i2c_fmt_data);
}

//v1.01c6: the Info text of a row: in font_0 (8 px a character) when it fits the column (to x 714, 31 characters),
//else in the narrower font_2 (about 40 characters) cut at the end of the column; font_0 again after it. The whole text
//(up to 63 characters) is kept for Save and the CSV file.
//#define I2CT_INFO_W   (714 - I2CT_X_INFO)
#define I2CT_INFO_W   (704 - I2CT_X_INFO)     //v1.01d6: up to the scroll bar (708)

#if 0     //v1.01d8: font_0 always, cut at the table's edge (the rows dragged left / right show the rest)
static void i2ct_info_text(int32 y, const char *s)
{
  char   b[I2C_INFO_LEN];
  uint32 n;

  for(n = 0; s[n]; n++);

  if((n * 8) <= I2CT_INFO_W)
  {
    display_text(I2CT_X_INFO, y + 2, (int8 *)s);
    return;
  }

  display_set_font(&font_2);

  for(n = 0; s[n] && (n < (sizeof(b) - 1)); n++)
  {
    b[n]     = s[n];
    b[n + 1] = 0;

    if(scope_text_width(b) > I2CT_INFO_W)
      break;
  }

  b[n] = 0;
  display_text(I2CT_X_INFO, y + 4, (int8 *)b);
  display_set_font(&font_0);
}
#endif
//v1.01d8: a text of the table in font_0 (8 px a character) from x, only the characters between x 6 and the scroll bar
static void i2ct_txt(int32 x, int32 y, const char *s)
{
  char  b[100];
  int32 i = 0, k = 0;

  for(; s[i] && ((x + (i * 8)) < 6); i++);

  x += i * 8;

  for(; s[i] && ((x + ((k + 1) * 8)) <= 706) && (k < 99); i++)
    b[k++] = s[i];

  b[k] = 0;

  if(k)
    display_text(x, y, (int8 *)b);
}

static void i2ct_info_text(int32 y, const char *s)
{
  i2ct_txt(I2CT_X_INFO, y + 2, s);
}

//v1.01d8: the widths of the columns Event, Value, Status by the longest text of each (as Save writes them), at least
//their heads; i2ct_hmax how far the rows may be dragged left
static void dec_row_fields(uint32 e, char f[6][72]);

static void i2ct_columns(void)
{
  static char f[6][72];
  uint32 e, k, len, mx[4] = { 5, 5, 6, 4 };

  for(e = 0; e < i2c_nev; e++)
  {
    dec_row_fields(e, f);

    for(k = 0; k < 4; k++)
    {
      for(len = 0; f[k + 2][len]; len++);

      if(len > mx[k])
        mx[k] = len;
    }
  }

  for(k = 0; k < 3; k++)
    if(mx[k] > 40)
      mx[k] = 40;

  i2ct_cx[0] = 120;
  i2ct_cx[1] = i2ct_cx[0] + (int32)(mx[0] * 8) + 16;
  i2ct_cx[2] = i2ct_cx[1] + (int32)(mx[1] * 8) + 16;
  i2ct_cx[3] = i2ct_cx[2] + (int32)(mx[2] * 8) + 16;
  i2ct_hmax  = i2ct_cx[3] + (int32)(mx[3] * 8) + 8 - 704;

  if(i2ct_hmax < 0)
    i2ct_hmax = 0;

  if(i2ct_hoff > i2ct_hmax)
    i2ct_hoff = i2ct_hmax;
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d1: Live and Watch.
//Live (dec_live, sector 711 word 144): while the List is open and the scope runs, every new capture is decoded
//and the List drawn again (scope_acquire_trace_data without drawing the trace, dec_live_capture); paused while the
//List is touched and 2 s after, and while a row is marked.
//Watch (dec_watch_view, word 145): the List shows one row per key (I2C address + register, UART line, SPI command, 1-Wire
//family + function, LIN / CAN ID, DMX channel) with its last value, the Info of the chip files, how often it was seen
//and how many captures ago. Every capture (dec_capture_seq) is taken in once, after the List's filter; Clear empties it.
uint8  dec_live          = 0;
uint8  dec_watch_view    = 0;
uint8  dec_live_capture  = 0;        //1 while the List lets the scope take a capture (the trace is not drawn)
uint32 dec_capture_seq   = 0;        //counted by scope_acquire_trace_data for each new capture

#define WATCH_MAX       64
#define WATCH_VAL       26
#define WATCH_INFO      44

//The columns of the Watch view
#define WATCH_X_KEY     8
#define WATCH_X_VAL     190
#define WATCH_X_INFO    400
#define WATCH_X_COUNT   600
#define WATCH_X_AGE     664

typedef struct
{
  uint32 key;                        //sort order and identity (protocol dependent)
  char   val[WATCH_VAL];
  char   info[WATCH_INFO];
  uint32 count;
  uint32 seen;                       //dec_capture_seq when it was last seen
} DECWATCH;

static DECWATCH dec_watch[WATCH_MAX];
static uint32   dec_watch_n     = 0;
static uint32   dec_watch_full  = 0;      //keys not taken (table full)
static uint32   dec_watch_seq   = 0xFFFFFFFF;     //the capture taken in last
static uint8    dec_watch_proto = 0xFF;

static void watch_clear(void)
{
  dec_watch_n    = 0;
  dec_watch_full = 0;
  dec_watch_seq  = 0xFFFFFFFF;
}

//A key's last value and info (sorted by key; a new key in its place)
static void watch_add(uint32 key, const char *val, const char *info)
{
  uint32 i, k;

  for(i = 0; (i < dec_watch_n) && (dec_watch[i].key < key); i++);

  if((i >= dec_watch_n) || (dec_watch[i].key != key))
  {
    if(dec_watch_n >= WATCH_MAX)
    {
      dec_watch_full++;
      return;
    }

    for(k = dec_watch_n; k > i; k--)
      dec_watch[k] = dec_watch[k - 1];

    dec_watch_n++;
    dec_watch[i].key   = key;
    dec_watch[i].count = 0;
  }

  *i2c_str(dec_watch[i].val, val, dec_watch[i].val + WATCH_VAL - 1) = 0;
  *i2c_str(dec_watch[i].info, info ? info : "", dec_watch[i].info + WATCH_INFO - 1) = 0;
  dec_watch[i].count++;
  dec_watch[i].seen = dec_capture_seq;
}

//A byte in HEX (with the List's 0x / format) after p, a space before it when not the first
static char *watch_byte(char *p, char *end, uint32 v, uint32 first)
{
  char t[12];

  if(!first)
    p = i2c_str(p, " ", end);

  i2ct_num(t, v, 8, scope_i2c_fmt_data);
  return(i2c_str(p, t, end));
}

//The last non empty Info of the rows a .. b - 1
static const char *watch_info(uint32 a, uint32 b)
{
  const char *s = "";

  for(; a < b; a++)
    if(i2ct_info[a][0] && (i2ct_info[a][0] != ' '))
      s = i2ct_info[a];

  return(s);
}

//The rows of the List (after its filter) into the Watch table, once per capture
static void watch_accumulate(void)
{
  uint32 e, s, k, n;
  char   v[WATCH_VAL], *p, *end = v + WATCH_VAL - 1;

  if(dec_watch_proto != scope_dec_proto)
  {
    watch_clear();
    dec_watch_proto = scope_dec_proto;
  }

  if(dec_watch_seq == dec_capture_seq)
    return;

  dec_watch_seq = dec_capture_seq;

  //UART: the last bytes of each line, as text when printable
  if(scope_dec_proto == DEC_UART)
  {
    uint32 line;

    for(line = 0; line < 2; line++)
    {
      char   txt[WATCH_VAL];
      uint32 m = 0, any = 0, last = 0;

      for(e = 0; e < i2c_nev; e++)
      {
        if((i2c_ev[e].type != DEC_EV_UART) || (i2c_ev[e].line != line))
          continue;

        //Keep the last WATCH_VAL - 1 characters
        if(m >= (WATCH_VAL - 1))
        {
          for(k = 1; k < m; k++)
            txt[k - 1] = txt[k];

          m--;
        }

        txt[m++] = ((i2c_ev[e].v16 >= 32) && (i2c_ev[e].v16 < 127)) ? (char)i2c_ev[e].v16 : '.';
        any  = 1;
        last = e;
      }

      txt[m] = 0;

      if(any)
        watch_add(line, txt, i2ct_info[last]);
    }

    return;
  }

  //DMX: each channel (the start code is not a key)
  if(scope_dec_proto == DEC_DMX)
  {
    for(e = 0; e < i2c_nev; e++)
    {
      if((i2c_ev[e].type != DEC_EV_DMXSLOT) || !i2c_ev[e].v16)
        continue;

      p = watch_byte(v, end, i2c_ev[e].value, 1);
      *p = 0;
      watch_add(i2c_ev[e].v16, v, i2ct_info[e]);
    }

    return;
  }

  //v1.01d7: IR: each protocol and address, the last command (unknown frames and Off rows are not keys)
  if(scope_dec_proto == DEC_IR)
  {
    char it[64];

    for(e = 0; e < i2c_nev; e++)
    {
      const I2CEVENT *ev = &i2c_ev[e];

      if((ev->type != DEC_EV_IRFRAME) || (ev->flags & (IR_FL_UNKNOWN | IR_FL_NOPREV)))
        continue;

      //p = ir_cmd_text(v, ev);
      //*p = 0;
      //ir_info_text(it, ev);
      //watch_add(((uint32)(ev->line % IR_CHOICES) << 24) | ((uint32)(ev->ack ? ev->ack : 8) << 16) | ev->v16, v, it);
      //v1.01d8: the key's name when the remote has it, else the command
      if(ir_key_name(e))
        i2c_str(v, ir_key_name(e), end);
      else
        *ir_cmd_text(v, ev) = 0;

      ir_info_text(it, e);
      watch_add(((uint32)ev->line << 24) | ((uint32)(ev->ack ? ev->ack : 8) << 16) | ev->v16, v, it);
    }

    return;
  }

  //v1.01d2: WS2812: each LED by its number, its colour
  if(scope_dec_proto == DEC_WS)
  {
    char wt[40];

    for(e = 0; e < i2c_nev; e++)
    {
      if(i2c_ev[e].type != DEC_EV_WSLED)
        continue;

      ws_value_text(wt, &i2c_ev[e], scope_i2c_fmt_data);
      i2c_str(v, wt, end);
      watch_add(i2c_ev[e].chk, v, i2ct_info[e]);
    }

    return;
  }

  //The others by their transactions (frames, packets): rows s .. e - 1 with the same number
  for(s = 0; s < i2c_nev; s = e)
  {
    for(e = s + 1; (e < i2c_nev) && (i2ct_trn[e] == i2ct_trn[s]); e++);

    p = v;
    *p = 0;

    if(scope_dec_proto == DEC_I2C)
    {
      //Address (+ register: the first byte written), then the data bytes; a write of only the register sets it
      uint32 addr = 0x100, rw = 0, reg = 0x100, nb = 0, d0 = s;

      for(k = s; k <= e; k++)
      {
        const I2CEVENT *ev = (k < e) ? &i2c_ev[k] : 0;

        //End of a part: an address byte, STOP or the end of the transaction
        if(!ev || (ev->type == I2C_EV_STOP) || ((ev->type == I2C_EV_BYTE) && (ev->addr == 1)))
        {
          if((addr < 0x100) && v[0])
            watch_add((addr << 10) | ((reg < 0x100) ? (0x200 | reg) : 0) | (rw << 8), v, watch_info(d0, k));

          if(ev && (ev->type == I2C_EV_BYTE))
          {
            addr = ev->value >> 1;
            rw   = ev->value & 1;
            nb   = 0;
            d0   = k;
            p    = v;
            *p   = 0;
          }

          continue;
        }

        if((ev->type != I2C_EV_BYTE) || ev->addr || (addr >= 0x100))
          continue;

        if(!rw && (nb == 0))
          reg = ev->value;
        else
          p = watch_byte(p, end, ev->value, v[0] == 0);

        nb++;
      }

      continue;
    }

    if(scope_dec_proto == DEC_SPI)
    {
      //The first word is the command, the rest the answer
      uint32 cmd = 0x10000;

      for(k = s, n = 0; k < e; k++)
      {
        if(i2c_ev[k].type != DEC_EV_SPIWORD)
          continue;

        if(n++ == 0)
          cmd = i2c_ev[k].v16;
        else
          p = watch_byte(p, end, i2c_ev[k].v16 & 0xFF, v[0] == 0);
      }

      if(cmd < 0x10000)
        watch_add(cmd, v[0] ? v : "-", watch_info(s, e));

      continue;
    }

    if(scope_dec_proto == DEC_1WIRE)
    {
      //ROM command, the ROM (Read / Match), the function command, its data
      uint32 rom = 0x100, fam = 0, fn = 0x100, b[24];

      for(k = s, n = 0; (k < e) && (n < 24); k++)
        if(i2c_ev[k].type == DEC_EV_OWBYTE)
          b[n++] = i2c_ev[k].value;

      if(n == 0)
        continue;

      rom = b[0];
      k   = 1;

      if(((rom == 0x33) || (rom == 0x55) || (rom == 0x69)) && (n >= 9))
      {
        fam = b[1];
        k   = 9;
      }
      else if((rom == 0xF0) || (rom == 0xEC))
        continue;

      if(k < n)
      {
        fn = b[k++];

        for(; k < n; k++)
          p = watch_byte(p, end, b[k], v[0] == 0);
      }

      watch_add((fam << 9) | ((fn < 0x100) ? (0x100 | fn) : 0), v[0] ? v : "-", watch_info(s, e));
      continue;
    }

    if(scope_dec_proto == DEC_LIN)
    {
      uint32 id = 0x100;

      for(k = s; k < e; k++)
      {
        if(i2c_ev[k].type != DEC_EV_LINBYTE)
          continue;

        if(i2c_ev[k].addr == 1)
          id = i2c_ev[k].value & 0x3F;
        else if(i2c_ev[k].addr == 2)
          p = watch_byte(p, end, i2c_ev[k].value, v[0] == 0);
      }

      if(id < 0x100)
        watch_add(id, v[0] ? v : "-", watch_info(s, e));

      continue;
    }

    if(scope_dec_proto == DEC_CAN)
    {
      uint32 id = 0xFFFFFFFF, nd = 0;
      char   inf[WATCH_INFO], *q = inf;

      inf[0] = 0;

      for(k = s; k < e; k++)
      {
        if(i2c_ev[k].type != DEC_EV_CANFIELD)
          continue;

        if(i2c_ev[k].addr == CAN_F_ID)
        {
          id = can_ev_id(&i2c_ev[k]) | ((i2c_ev[k].flags & CAN_FL_EXT) ? 0x80000000 : 0);
          q  = i2c_str(inf, i2ct_info[k], inf + WATCH_INFO - 1);
        }
        else if(i2c_ev[k].addr == CAN_F_DATA)
        {
          if(nd++ < 8)
            p = watch_byte(p, end, i2c_ev[k].value, v[0] == 0);
        }
      }

      *q = 0;

      //The last decoded value of the frame after the ID name
      {
        const char *dv = watch_info(s, e);

        if(dv[0] && (dv != inf))
        {
          q = i2c_str(q, inf[0] ? ": " : "", inf + WATCH_INFO - 1);
          *i2c_str(q, dv, inf + WATCH_INFO - 1) = 0;
        }
      }

      if(nd > 8)
        p = i2c_str(p, " ..", end);

      *p = 0;

      if(id != 0xFFFFFFFF)
        watch_add(id, v[0] ? v : "-", inf);

      continue;
    }
  }
}

//The key of a Watch row as text
static void watch_key_text(char *t, uint32 key)
{
  char *p = t, *end = t + 23;

  switch(scope_dec_proto)
  {
    case DEC_I2C:
      p = i2ct_num(t, key >> 10, 7, scope_i2c_fmt_addr);
      p = i2c_str(p, (key & 0x100) ? " R" : " W", end);

      if(key & 0x200)
      {
        p = i2c_str(p, " reg ", end);
        p = i2ct_num(p, key & 0xFF, 8, scope_i2c_fmt_addr);
      }
      break;

    case DEC_UART:  p = i2c_str(t, key ? "RX" : "TX", end); break;
    case DEC_SPI:   p = i2c_str(t, "Cmd ", end); p = i2ct_num(p, key, scope_spi_16 ? 16 : 8, scope_i2c_fmt_data); break;

    case DEC_1WIRE:
      p = i2c_str(t, "Fam ", end);
      p = i2ct_num(p, key >> 9, 8, 0);

      if(key & 0x100)
      {
        p = i2c_str(p, " Fn ", end);
        p = i2ct_num(p, key & 0xFF, 8, 0);
      }
      break;

    //case DEC_LIN:   p = i2c_str(t, "ID ", end); p = i2ct_num(p, key, 6, scope_i2c_fmt_data); break;
    case DEC_LIN:   p = i2c_str(t, "ID ", end); p = i2ct_num(p, key, 6, scope_i2c_fmt_addr); break;     //v1.01d6: PID format
    case DEC_CAN:   p = can_id_text(t, key & 0x1FFFFFFF, key >> 31, (scope_i2c_fmt_addr == 2) ? 0 : scope_i2c_fmt_addr); break;
    case DEC_DMX:   p = scope_print_decimal(i2c_str(t, "Ch ", end), (int32)key, 0, 0); break;
    case DEC_WS:    p = scope_print_decimal(i2c_str(t, "LED ", end), (int32)key, 0, 0); break;     //v1.01d2

    //v1.01d7: IR: the protocol and the address (key: protocol << 24, address bits << 16, address)
    case DEC_IR:
      p = i2c_str(t, ir_pname(key >> 24), end);     //v1.01d8
      p = i2c_str(p, " ", end);
      p = i2ct_num(p, key & 0xFFFF, (key >> 16) & 0xFF, scope_i2c_fmt_addr);
      break;
    default:        break;
  }

  *p = 0;
}

//v1.01d1: a small one line button of the right column (Live, Watch)
static void i2ct_sbutton(int32 y, const char *text, uint32 color, uint32 on)
{
  display_set_fg_color(on ? color : I2CT_PB_FILL);
  display_fill_rounded_rect(I2CT_PB_X, y, I2CT_PB_W, I2CT_SB_H, 3);
  display_set_fg_color(color);
  display_draw_rounded_rect(I2CT_PB_X, y, I2CT_PB_W, I2CT_SB_H, 3);
  display_set_font(&font_3);
  display_set_fg_color(on ? BLACK_COLOR : WHITE_COLOR);
  display_text(I2CT_PB_X + (I2CT_PB_W / 2) - ((int32)scope_text_width(text) / 2), y + 10, (int8 *)text);     //v1.01d9: 36 high
}

//#define DEC_LIVE_Y      308
//#define DEC_WATCH_Y     342
//v1.01d9: the right column evenly: 12 px under Close, 5 px between the others (Addr 54, Data 103, Chip 152, Next 201,
//Filter 250, Live 299, Watch 340, Save 381, Load 430), Live and Watch 36 high (were 30)
#define DEC_LIVE_Y      299
#define DEC_WATCH_Y     340
//(I2CT_Y_* with I2CT_PB_X)
#define DEC_LIVE_HOLD   2000     //ms after the last touch of the List before Live goes on
static uint8  dec_live_paused = 0;
static uint32 dec_live_touch  = 0;   //timer0 ticks of the last touch in the List

//Live: green when it runs, yellow "Paused" while held (touch, marked row) or the scope is stopped, dark when off
static void i2ct_live_button(void)
{
  uint32 held = dec_live && (dec_live_paused || !scopesettings.runstate);

  i2ct_sbutton(DEC_LIVE_Y, held ? "Paused" : "Live", held ? YELLOW_COLOR : GREEN_COLOR, dec_live);
}

//The Watch view of the List
static void watch_draw(uint32 top)
{
  char   t[24];
  uint32 r, i;
  int32  y;

  //The capture shown now taken in (once)
  watch_accumulate();

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 0, 800, 480);
  i2ct_frame();

  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  display_text(10, 7, "Watch");
  display_set_font(&font_0);
  display_set_fg_color(WHITE_COLOR);
  //*scope_print_decimal(t, dec_watch_n, 0, 0) = 0;
  //display_text(90, 9, t);
  //display_text(140, 9, (int8 *)dec_names[scope_dec_proto % DEC_PROTOS]);
  //v1.01d6: the count in the bottom band
  display_text(90, 9, (int8 *)dec_names[scope_dec_proto % DEC_PROTOS]);

  if(dec_watch_full)
  {
    display_set_fg_color(YELLOW_COLOR);
    //display_text(200, 9, "full");
    display_text(150, 9, "full");
  }

  if(i2ct_status[0])
  {
    display_set_font(&font_3);
    display_set_fg_color(YELLOW_COLOR);
    display_text(440, 7, (int8 *)i2ct_status);
  }

  //Column heads
  display_set_font(&font_0);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(4, I2CT_Y0 - 22, I2CT_W, 20);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_text(WATCH_X_KEY,   I2CT_Y0 - 20, "Key");
  display_text(WATCH_X_VAL,   I2CT_Y0 - 20, "Last value");
  display_text(WATCH_X_INFO,  I2CT_Y0 - 20, "Info");
  display_text(WATCH_X_COUNT, I2CT_Y0 - 20, "Count");
  display_text(WATCH_X_AGE,   I2CT_Y0 - 20, "Age");

  if(!dec_watch_n)
  {
    display_set_fg_color(LIGHTGREY_COLOR);
    display_text(10, I2CT_Y0 + 10, "Nothing seen yet (Live on and RUN fill the table capture by capture)");
  }

  for(r = 0; (r < I2CT_ROWS) && ((top + r) < dec_watch_n); r++)
  {
    DECWATCH *w = &dec_watch[top + r];

    y = I2CT_Y0 + (r * I2CT_ROW_H);
    display_set_fg_color((r & 1) ? 0x00202830 : 0x00101418);
    display_fill_rect(4, y, I2CT_W, I2CT_ROW_H);

    display_set_font(&font_0);
    watch_key_text(t, w->key);
    display_set_fg_color(ORANGE_COLOR);
    display_text(WATCH_X_KEY, y + 2, t);

    display_set_fg_color(WHITE_COLOR);
    display_text(WATCH_X_VAL, y + 2, w->val);

    //The Info cut at the Count column
    {
      char ib[WATCH_INFO];

      for(i = 0; w->info[i] && (i < ((WATCH_X_COUNT - WATCH_X_INFO) / 8) - 1); i++)
        ib[i] = w->info[i];

      ib[i] = 0;
      display_set_fg_color(0x0080C0FF);
      display_text(WATCH_X_INFO, y + 2, ib);
    }

    display_set_fg_color(LIGHTGREY_COLOR);
    *scope_print_decimal(t, (int32)w->count, 0, 0) = 0;
    display_text(WATCH_X_COUNT, y + 2, t);
    *scope_print_decimal(t, (int32)(dec_capture_seq - w->seen), 0, 0) = 0;
    display_set_fg_color((dec_capture_seq == w->seen) ? GREEN_COLOR : LIGHTGREY_COLOR);
    display_text(WATCH_X_AGE, y + 2, t);
  }

  //The right column: Close, formats, Chip, Clear, Filter, Live, Watch, Save
  i2ct_close_button();

  if(scope_dec_proto == DEC_I2C)
    i2ct_fmt_button(54, "Addr", scope_i2c_fmt_addr, ORANGE_COLOR);
  else if(scope_dec_proto == DEC_LIN)     //v1.01d6: own format of the PID
    i2ct_fmt_button(54, "PID", scope_i2c_fmt_addr, ORANGE_COLOR);
  else if(scope_dec_proto == DEC_IR)      //v1.01d7
    i2ct_fmt_button(54, "Addr", scope_i2c_fmt_addr, ORANGE_COLOR);

  i2ct_fmt_button(I2CT_Y_DATA, "Data", scope_i2c_fmt_data, 0x0060B0FF);

  if(scope_dec_proto == DEC_I2C)
    i2ct_pbutton(I2CT_Y_CHIP, "Chip", i2c_choice_short(), 0x0040C040, 0);
  else if(dec_xc_kind() < XC_KINDS)
    i2ct_pbutton(I2CT_Y_CHIP, "Chip", xc_choice_short(), 0x0040C040, 0);
  else if(scope_dec_proto == DEC_IR)     //v1.01d7
    i2ct_pbutton(I2CT_Y_CHIP, ir_proto_short(), ir_rem_short(), IR_COLOR, 0);     //v1.01d8: one button: the protocol and the remote

  i2ct_pbutton(I2CT_Y_NEXT, "Clear", "Watch", YELLOW_COLOR, 0);
  {
    char ft[24];

    i2ct_pbutton(I2CT_Y_FILT, "Filter", i2ct_filter_name(ft), 0x00C0C0C0, 0);
  }
  i2ct_live_button();
  i2ct_sbutton(DEC_WATCH_Y, "Watch", 0x0080C0FF, 1);
  i2ct_pbutton(I2CT_Y_SAVE, "Save", "Watch", 0x0060A0FF, 0);

  i2ct_frame_end(dec_watch_n, "keys", top, I2CT_ROWS, dec_watch_n);     //v1.01d6

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

static uint32 dec_name_can(uint32 e);     //v1.01d9

//v1.01d9: Edit name / Delete name in the title band when a row with a name is tapped (marked)
#define DN_EDIT_X   440
#define DN_DEL_X    574
#define DN_BTN_W    128

static void i2ct_name_buttons(void)
{
  display_set_fg_color(I2CT_BAND_FILL);
  display_fill_rect(DN_EDIT_X - 4, 4, 280, 22);
  display_set_fg_color(0x002070D0);
  display_fill_rounded_rect(DN_EDIT_X, 4, DN_BTN_W, 22, 3);
  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(DN_DEL_X, 4, DN_BTN_W, 22, 3);
  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(DN_EDIT_X + ((DN_BTN_W - (int32)scope_text_width("Edit name")) / 2), 6, "Edit name");
  display_text(DN_DEL_X + ((DN_BTN_W - (int32)scope_text_width("Delete name")) / 2), 6, "Delete name");
}

static void i2ct_draw(uint32 top)
{
  char   t[24], *q;
  uint32 r, e, ntr = 0;
  int32  y, bh, by;
  const char *tnoun = "";     //v1.01d6: the word of the count in the bottom band
  int32  tx = 220;            //v1.01d6: x of the channels after the title
  I2CEVENT *ev;

  //v1.01d1: the Watch view instead of the rows
  if(dec_watch_view)
  {
    watch_draw(top);
    return;
  }

  //v1.01d8: the columns as wide as their texts
  i2ct_columns();

  //Drawn off screen, then copied (no flicker while dragging)
  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 0, 800, 480);
  i2ct_frame();     //v1.01b5

  for(e = 0; e < i2c_nev; e++)
    //if((i2c_ev[e].type == I2C_EV_START) || (i2c_ev[e].type == DEC_EV_SPIFRAME) || (i2c_ev[e].type == DEC_EV_UART) ||
    //   (i2c_ev[e].type == DEC_EV_OWRESET) || (i2c_ev[e].type == DEC_EV_LINBREAK))     //v1.01b2
    if(dec_ev_trn_start(i2c_ev[e].type))     //v1.01c8: + CAN SOF
      ntr++;

  //Title
  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  //display_text(10, 10, "I2C transactions");
  //v1.01b1: per protocol
  //display_text(10, 10, (scope_dec_proto == DEC_UART) ? "UART bytes" : (scope_dec_proto == DEC_SPI) ? "SPI frames" : "I2C transactions");
  {
    //static const char *const title[DEC_PROTOS] = { "I2C transactions", "UART bytes", "SPI frames", "1-Wire resets", "LIN frames" };
    //static const char *const title[DEC_PROTOS] = { "I2C transactions", "UART bytes", "SPI frames", "1-Wire resets", "LIN frames", "CAN frames" };     //v1.01c3
    //static const char *const title[DEC_PROTOS] = { "I2C transactions", "UART bytes", "SPI frames", "1-Wire resets", "LIN frames", "CAN frames", "DMX packets" };     //v1.01c9
    //static const char *const title[DEC_PROTOS] = { "I2C transactions", "UART bytes", "SPI frames", "1-Wire resets", "LIN frames", "CAN frames", "DMX packets", "WS2812 frames" };     //v1.01d2
    static const char *const title[DEC_PROTOS] = { "I2C transactions", "UART bytes", "SPI frames", "1-Wire resets", "LIN frames", "CAN frames", "DMX packets", "WS2812 frames", "IR frames" };     //v1.01d7
    display_text(10, 7, (int8 *)title[scope_dec_proto % DEC_PROTOS]);
    //v1.01d6: the count in the bottom band (the word of the title after its space), the channels right after the title
    for(tnoun = title[scope_dec_proto % DEC_PROTOS]; *tnoun && (*tnoun != ' '); tnoun++);
    if(*tnoun) tnoun++;
    tx = 10 + (int32)scope_text_width((char *)title[scope_dec_proto % DEC_PROTOS]) + 16;
  }
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_0);
  //q = scope_print_decimal(t, ntr, 0, 0);
  //*q = 0;
  //display_text(170, 9, t);
  //v1.01b2: the channels as Swap sets them
  {
    static const char *const ch[DEC_PROTOS][2] =
    {
      { "SDA = CH1, SCL = CH2", "SDA = CH2, SCL = CH1" }, { "TX = CH1, RX = CH2", "TX = CH2, RX = CH1" },
      { "SCLK = CH1, data = CH2", "SCLK = CH2, data = CH1" }, { "1-Wire on CH1", "1-Wire on CH2" }, { "LIN on CH1", "LIN on CH2" },
      { "CAN on CH1", "CAN on CH2" },     //v1.01c3
      { "DMX on CH1", "DMX on CH2" },     //v1.01c9
      { "DIN on CH1", "DIN on CH2" },     //v1.01d2: WS2812
      { "IR receiver on CH1", "IR receiver on CH2" }     //v1.01d7
    };
    //display_text(220, 9, (int8 *)ch[scope_dec_proto % DEC_PROTOS][scope_dec_swap ? 1 : 0]);
    display_text(tx, 9, (int8 *)ch[scope_dec_proto % DEC_PROTOS][scope_dec_swap ? 1 : 0]);     //v1.01d6
  }

  //v1.01a5: the formats of addresses and data
  //v1.01a6: right under Close, orange (addresses) and blue (data) as in the table
  //v1.01b1: UART / SPI have data only (no addresses, no chips)
  if(scope_dec_proto == DEC_I2C)
    i2ct_fmt_button(54,  "Addr", scope_i2c_fmt_addr, ORANGE_COLOR);     //v1.01b5: 54 / 104 (were 56 / 112)
  else if(scope_dec_proto == DEC_LIN)     //v1.01d6: own format of the PID
    i2ct_fmt_button(54,  "PID", scope_i2c_fmt_addr, ORANGE_COLOR);
  else if(scope_dec_proto == DEC_IR)      //v1.01d7: the address of the IR frames
    i2ct_fmt_button(54,  "Addr", scope_i2c_fmt_addr, ORANGE_COLOR);

  i2ct_fmt_button(I2CT_Y_DATA, "Data", scope_i2c_fmt_data, 0x0060B0FF);

  //v1.01a7: the chip of the Info column
  if(scope_dec_proto == DEC_I2C)
  {
  //display_set_fg_color(0x0040C040);
  //display_fill_rounded_rect(720, 168, 76, 48, 3);
  //display_set_fg_color(BLACK_COLOR);
  //display_set_font(&font_3);
  //v1.01b3: centred (were from x 730)
  //display_text(758 - ((int32)scope_text_width("Chip") / 2), 173, "Chip");
  //display_text(758 - ((int32)scope_text_width(i2c_choice_short()) / 2), 193, (int8 *)i2c_choice_short());
  i2ct_pbutton(I2CT_Y_CHIP, "Chip", i2c_choice_short(), 0x0040C040, 0);     //v1.01b5
  }
  //v1.01c2: the chips of \ow_chips and \spi_chips
  //else if((scope_dec_proto == DEC_1WIRE) || (scope_dec_proto == DEC_SPI))
  //else if((scope_dec_proto == DEC_1WIRE) || (scope_dec_proto == DEC_SPI) || (scope_dec_proto == DEC_CAN))     //v1.01c8: + CAN
  else if(dec_xc_kind() < XC_KINDS)     //v1.01c9: + DMX
    i2ct_pbutton(I2CT_Y_CHIP, "Chip", xc_choice_short(), 0x0040C040, 0);
  else if(scope_dec_proto == DEC_IR)     //v1.01d7: the IR protocol instead of a chip
    i2ct_pbutton(I2CT_Y_CHIP, ir_proto_short(), ir_rem_short(), IR_COLOR, 0);     //v1.01d8: one button: the protocol and the remote
  else if(scope_dec_proto == DEC_UART)     //v1.01e0: the bytes or the lines (ASCII / HEX)
    i2ct_pbutton(I2CT_Y_CHIP, "View", (scope_uart_view == 1) ? "ASCII" : (scope_uart_view == 2) ? "HEX" : "Bytes", 0x0060B0FF, 0);

  //i2ct_button(714, 4, 80, "Close");
  //i2ct_button(720, 4, 76, "Close");
  i2ct_close_button();     //v1.01b5

  //v1.01b4: Next NACK / error, Save and Load; what Save / Load did (v1.01b5: lighter buttons, 210 / 378 / 428)
  i2ct_pbutton(I2CT_Y_NEXT, "Next", (scope_dec_proto == DEC_I2C) ? "NACK" : "error", YELLOW_COLOR, 0);
  {
    char ft[24];

    i2ct_pbutton(I2CT_Y_FILT, "Filter", i2ct_filter_name(ft), 0x00C0C0C0, 0);     //v1.01b6
  }
  i2ct_live_button();                                  //v1.01d1
  i2ct_sbutton(DEC_WATCH_Y, "Watch", 0x0080C0FF, 0);
  i2ct_pbutton(I2CT_Y_SAVE, "Save", "List", 0x0060A0FF, 0);
  i2ct_pbutton(I2CT_LAST_Y, "Load", "List", 0x0060D060, 0);     //v1.01d7: was 428

  if(i2ct_status[0])
  {
    display_set_font(&font_3);
    display_set_fg_color(YELLOW_COLOR);
    display_text(440, 7, (int8 *)i2ct_status);
  }
  else
  {
    //v1.01b8: the statistics of the record: NACK / errors, the measured rate (UART / LIN)
    q = i2c_str(t, (scope_dec_proto == DEC_I2C) ? "NACK " : "Errors ", t + 23);
    q = scope_print_decimal(q, dec_stat_err, 0, 0);

    //if(dec_stat_baud && ((scope_dec_proto == DEC_UART) || (scope_dec_proto == DEC_LIN)))
    if(dec_stat_baud && ((scope_dec_proto == DEC_UART) || (scope_dec_proto == DEC_LIN) || (scope_dec_proto == DEC_CAN)))     //v1.01c8
    {
      q = i2c_str(q, "  ~", t + 23);
      q = scope_print_decimal(q, dec_stat_baud, 0, 0);
      i2c_str(q, " Bd", t + 23);
    }
    else
      *q = 0;

    display_set_font(&font_3);
    display_set_fg_color(dec_stat_real ? DEC_ERR_COLOR : dec_stat_err ? YELLOW_COLOR : LIGHTGREY_COLOR);     //v1.01c0: only normal NACKs: yellow
    display_text(440, 7, (int8 *)t);
  }

  //v1.01d9: a marked row with a name: Edit / Delete over the status
  if((i2ct_mark >= 0) && dec_name_can((uint32)i2ct_mark))
    i2ct_name_buttons();

  //Column heads
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(4, I2CT_Y0 - 22, I2CT_W, 20);
  display_set_fg_color(LIGHTGREY_COLOR);
  i2ct_txt(I2CT_X_NUM,   I2CT_Y0 - 20, "#");
  i2ct_txt(I2CT_X_TIME,  I2CT_Y0 - 20, "Time");
  i2ct_txt(I2CT_X_EVENT, I2CT_Y0 - 20, (scope_dec_proto == DEC_UART) ? "Line" : "Event");
  i2ct_txt(I2CT_X_VALUE, I2CT_Y0 - 20, "Value");
  i2ct_txt(I2CT_X_ACK,   I2CT_Y0 - 20, (scope_dec_proto == DEC_I2C) ? "Ack" : "Status");
  i2ct_txt(I2CT_X_INFO,  I2CT_Y0 - 20, (scope_dec_proto == DEC_UART) ? (scope_uart_view ? "Text" : "Char") : "Info");     //v1.01c2: SPI has Info too
  (void)dec_names;

  if(!i2c_nev)
  {
    display_set_fg_color(LIGHTGREY_COLOR);
    //display_text(10, I2CT_Y0 + 10, "No I2C data in the record (SDA on CH1, SCL on CH2, both on; STOP and look again)");
    if(scope_dec_proto == DEC_UART)
      display_text(10, I2CT_Y0 + 10, dec_err ? "Too few samples per bit for the baud rate: use a shorter time/div" :
                                               "No UART data in the record (TX on CH1, RX on CH2, baud rate?; STOP and look again)");
    else if(scope_dec_proto == DEC_SPI)
      display_text(10, I2CT_Y0 + 10, "No SPI data in the record (SCLK on CH1, data on CH2, both on; STOP and look again)");
    else if(scope_dec_proto == DEC_1WIRE)
      display_text(10, I2CT_Y0 + 10, dec_err ? "Too few samples for 1-Wire: at least 0.5 MSa/s (overdrive 4 MSa/s)" :
                                               "No 1-Wire data in the record (line on CH1; STOP and look again)");
    else if(scope_dec_proto == DEC_LIN)
      display_text(10, I2CT_Y0 + 10, dec_err ? "Too few samples per bit for the baud rate: use a shorter time/div" :
                                               "No LIN data in the record (line on CH1, baud rate?; STOP and look again)");
    else if(scope_dec_proto == DEC_CAN)     //v1.01c3 (v1.01c8: the decoder)
      //display_text(10, I2CT_Y0 + 10, "CAN decoder: not yet");
      display_text(10, I2CT_Y0 + 10, dec_err ? "Too few samples per bit for the CAN rate (3 needed): use a shorter time/div" :
                                               "No CAN frames in the record (line on CH1, bit rate, Norm / CAN_H?; STOP and look again)");
    else if(scope_dec_proto == DEC_DMX)     //v1.01c9
      display_text(10, I2CT_Y0 + 10, dec_err ? "Too few samples per DMX bit (3 needed, 750 kSa/s): use a shorter time/div" :
                                               "No DMX packet in the record (line on CH1, a BREAK needed, Norm / Inv?; STOP and look again)");
    else if(scope_dec_proto == DEC_WS)     //v1.01d2
      display_text(10, I2CT_Y0 + 10, dec_err ? "Too few samples for WS2812: at least 10 MSa/s (use a shorter time/div)" :
                                               "No WS2812 frame in the record (DIN on CH1, a RESET (low) needed; STOP and look again)");
    else if(scope_dec_proto == DEC_IR)     //v1.01d7
      display_text(10, I2CT_Y0 + 10, dec_err ? "Too few samples for IR: at least 20 kSa/s (use a shorter time/div)" :
                                               "No IR frame in the record (receiver OUT on CH1; a frame takes ~70 ms: 10 ms/div; STOP)");
    else
      display_text(10, I2CT_Y0 + 10, "No I2C data in the record (SDA on CH1, SCL on CH2, both on; STOP and look again)");
  }

  display_set_font(&font_0);     //v1.01d8: the rows in font_0 (8 px a character: the columns, the cut at the edge)

  for(r = 0; (r < I2CT_ROWS) && ((top + r) < i2c_nev); r++)
  {
    ev = &i2c_ev[top + r];
    y  = I2CT_Y0 + (r * I2CT_ROW_H);

    //Shade of the transaction
    display_set_fg_color((i2ct_trn[top + r] & 1) ? 0x00202830 : 0x00101418);
    display_fill_rect(4, y, I2CT_W, I2CT_ROW_H);

    //v1.01b2: the rows of 1-Wire and LIN
    if(ev->type >= DEC_EV_OWRESET)
    {
      //if((ev->type == DEC_EV_OWRESET) || (ev->type == DEC_EV_LINBREAK))
      if((ev->type == DEC_EV_OWRESET) || (ev->type == DEC_EV_LINBREAK) || (ev->type == DEC_EV_CANSOF) ||     //v1.01c8
         (ev->type == DEC_EV_DMXBREAK) ||   //v1.01c9
         (ev->type == DEC_EV_WSRESET) ||    //v1.01d2
         (ev->type == DEC_EV_IRFRAME) || (ev->type == DEC_EV_IRBURST))     //v1.01d7
      {
        display_set_fg_color(LIGHTGREY_COLOR);
        display_draw_horz_line(y, 4, 4 + I2CT_W - 1);
        display_set_fg_color(WHITE_COLOR);
        scope_print_decimal(t, i2ct_trn[top + r], 0, 0);
        i2ct_txt(I2CT_X_NUM, y + 2, t);
      }

      display_set_fg_color(LIGHTGREY_COLOR);
      i2c_time_text(t, ev->i0);
      i2ct_txt(I2CT_X_TIME, y + 2, t);

      //v1.01d7: IR: the protocol, the address (Addr format, orange) and the command (Data format, blue), the status
      //(Repeat in light blue, errors red), the Info; Off: the mark and the space after it
      if((ev->type == DEC_EV_IRFRAME) || (ev->type == DEC_EV_IRPULSE) || (ev->type == DEC_EV_IRBURST) || (ev->type == DEC_EV_IRSPACE))     //v1.01d8: + SPACE
      {
        char   at[40], ct[40], it[64];
        uint32 la, lc;

        //display_set_fg_color((ev->type == DEC_EV_IRFRAME) ? IR_COLOR : 0x0060B0FF);
        display_set_fg_color((ev->type == DEC_EV_IRFRAME) ? IR_COLOR : (ev->type == DEC_EV_IRSPACE) ? IR_SPACE_COLOR : IR_MARK_COLOR);     //v1.01d8
        i2ct_txt(I2CT_X_EVENT, y + 2, (int8 *)ir_ev_name(ev));

        if(ev->type != DEC_EV_IRFRAME)
        {
          ir_value_text(at, ev, " ");
          //display_set_fg_color(0x0060B0FF);
          i2ct_txt(I2CT_X_VALUE, y + 2, at);
        }
        else if(!(ev->flags & (IR_FL_UNKNOWN | IR_FL_NOPREV)))
        {
          la = (uint32)(ir_addr_text(at, ev) - at);
          lc = (uint32)(ir_cmd_text(ct, ev) - ct);

          //Both in font_0 when they fit the column (21 characters), else in the narrower font_2
          //v1.01d8: the column is as wide as they need: font_0 always
          (void)lc;

          if(1)
          {
            display_set_fg_color(ORANGE_COLOR);
            i2ct_txt(I2CT_X_VALUE, y + 2, at);
            display_set_fg_color(0x0060B0FF);
            i2ct_txt(I2CT_X_VALUE + (int32)((la + 1) * 8), y + 2, ct);
          }
          else
          {
            display_set_font(&font_2);
            display_set_fg_color(ORANGE_COLOR);
            i2ct_txt(I2CT_X_VALUE, y + 2, at);
            display_set_fg_color(0x0060B0FF);
            i2ct_txt(I2CT_X_VALUE + (int32)scope_text_width(at) + 6, y + 2, ct);
            display_set_font(&font_0);
          }
        }

        display_set_fg_color(dec_ev_error(top + r) ? DEC_ERR_COLOR : (ev->flags & IR_FL_REPEAT) ? 0x0080C0FF : GREEN_COLOR);
        i2ct_txt(I2CT_X_ACK, y + 2, (int8 *)ir_status_text(ev));

        ir_info_text(it, top + r);     //v1.01d8: by the row (the remote and key of irx)

        if(it[0])
        {
          display_set_fg_color((ev->type == DEC_EV_IRFRAME) && (ev->flags & IR_FL_ERRORS) ? DEC_ERR_COLOR : WHITE_COLOR);
          i2ct_info_text(y, it);
        }

        continue;
      }

      //v1.01c9: DMX: BREAK (and MAB), the slots "SC" / "Ch n" with the value, the status and the fixture's channel
      if((ev->type == DEC_EV_DMXBREAK) || (ev->type == DEC_EV_DMXSLOT))
      {
        dmx_row_text(t, ev, 0);
        display_set_fg_color((ev->type == DEC_EV_DMXBREAK) ? GREEN_COLOR : ev->v16 ? 0x0060B0FF : ORANGE_COLOR);
        i2ct_txt(I2CT_X_EVENT, y + 2, t);

        if(ev->type == DEC_EV_DMXSLOT)
        {
          i2ct_num(t, ev->value, 8, scope_i2c_fmt_data);
          i2ct_txt(I2CT_X_VALUE, y + 2, t);
        }

        display_set_fg_color(dec_ev_error(top + r) ? DEC_ERR_COLOR : GREEN_COLOR);
        i2ct_txt(I2CT_X_ACK, y + 2, (int8 *)dmx_status_text(ev));

        if(i2ct_info[top + r][0])
        {
          display_set_fg_color(WHITE_COLOR);
          i2ct_info_text(y, i2ct_info[top + r]);
        }

        continue;
      }

      //v1.01d2: WS2812: RESET (latch), the LEDs "LED n" with the colour, the status, a patch of the colour and R G B
      if((ev->type == DEC_EV_WSRESET) || (ev->type == DEC_EV_WSLED))
      {
        char wt[40];

        if(ev->type == DEC_EV_WSRESET)
        {
          display_set_fg_color(GREEN_COLOR);
          i2ct_txt(I2CT_X_EVENT, y + 2, "RESET");
          display_set_fg_color((ev->flags & WS_FL_SHORT) ? YELLOW_COLOR : GREEN_COLOR);
          i2ct_txt(I2CT_X_ACK, y + 2, (ev->flags & WS_FL_SHORT) ? "Short" : "OK");

          if(i2ct_info[top + r][0])
          {
            display_set_fg_color(WHITE_COLOR);
            i2ct_info_text(y, i2ct_info[top + r]);
          }

          continue;
        }

        display_set_fg_color(WS_COLOR);
        scope_print_decimal(i2c_str(wt, "LED ", wt + 39), ev->chk, 0, 0);
        i2ct_txt(I2CT_X_EVENT, y + 2, wt);
        ws_value_text(wt, ev, scope_i2c_fmt_data);

        //BIN (3 or 4 bytes) in the narrower font, the status only when not OK (it would be covered)
        //v1.01d8: font_0 always (the column is as wide as the text)
        i2ct_txt(I2CT_X_VALUE, y + 2, wt);

        //if((scope_i2c_fmt_data != 2) || (ev->flags & WS_FL_PART))
        {
          display_set_fg_color((ev->flags & WS_FL_PART) ? DEC_ERR_COLOR : GREEN_COLOR);
          i2ct_txt(I2CT_X_ACK, y + 2, (ev->flags & WS_FL_PART) ? "Part" : "OK");
        }

        //The colour as a patch (grey frame: black is seen too), then the Info
        {
          uint32 rgb, w;

          ws_rgbw(ev, &rgb, &w);

          if((I2CT_X_INFO >= 6) && (I2CT_X_INFO <= 688))     //v1.01d8: only when in view
          {
            display_set_fg_color(rgb);
            display_fill_rect(I2CT_X_INFO, y + 3, 16, I2CT_ROW_H - 6);
            display_set_fg_color(LIGHTGREY_COLOR);
            display_draw_rect(I2CT_X_INFO, y + 3, 16, I2CT_ROW_H - 6);
          }
        }

        if(i2ct_info[top + r][0])
        {
          display_set_fg_color(WHITE_COLOR);
          i2ct_txt(I2CT_X_INFO + 22, y + 2, i2ct_info[top + r]);
        }

        continue;
      }

      //v1.01c8: CAN: SOF, then the fields (Event, Value, Status, Info)
      if(ev->type == DEC_EV_CANSOF)
      {
        display_set_fg_color(GREEN_COLOR);
        i2ct_txt(I2CT_X_EVENT, y + 2, "SOF");
        continue;
      }

      if(ev->type == DEC_EV_CANFIELD)
      {
        static const char *const role[6] = { "ID", "DLC", "DATA", "CRC", "ACK", "ERROR" };

        display_set_fg_color(can_field_color(ev));
        i2ct_txt(I2CT_X_EVENT, y + 2, (int8 *)role[(ev->addr < 6) ? ev->addr : 5]);
        can_value_text(t, ev);
        i2ct_txt(I2CT_X_VALUE, y + 2, t);
        display_set_fg_color(dec_ev_error(top + r) ? DEC_ERR_COLOR : GREEN_COLOR);
        i2ct_txt(I2CT_X_ACK, y + 2, (int8 *)can_status_text(ev));

        if(i2ct_info[top + r][0])
        {
          display_set_fg_color(WHITE_COLOR);
          i2ct_info_text(y, i2ct_info[top + r]);
        }

        continue;
      }

      if(ev->type == DEC_EV_OWRESET)
      {
        display_set_fg_color(GREEN_COLOR);
        i2ct_txt(I2CT_X_EVENT, y + 2, "RESET");
        display_set_fg_color((ev->flags & 1) ? GREEN_COLOR : DEC_ERR_COLOR);     //v1.01b9: errors in yellow, not red
        i2ct_txt(I2CT_X_ACK, y + 2, (ev->flags & 1) ? "Presence" : "No presence");
        continue;
      }

      if(ev->type == DEC_EV_LINBREAK)
      {
        display_set_fg_color(GREEN_COLOR);
        i2ct_txt(I2CT_X_EVENT, y + 2, "BREAK");
        continue;
      }

      if(ev->type == DEC_EV_OWBYTE)
      {
        display_set_fg_color(i2ct_info[top + r][0] && (i2ct_info[top + r][0] != ' ') ? ORANGE_COLOR : 0x0060B0FF);
        i2ct_txt(I2CT_X_EVENT, y + 2, "BYTE");
        i2ct_num(t, ev->value, 8, scope_i2c_fmt_data);
        i2ct_txt(I2CT_X_VALUE, y + 2, t);
        //display_set_fg_color(GREEN_COLOR);
        //i2ct_txt(I2CT_X_ACK, y + 2, "OK");
        //v1.01b4: a CRC byte checked: right or wrong and the right value
        display_set_fg_color((ev->flags & 2) ? DEC_ERR_COLOR : GREEN_COLOR);     //v1.01b9: errors in yellow, not red
        i2ct_txt(I2CT_X_ACK, y + 2, (ev->flags & 2) ? "Bad CRC" : (ev->flags & 4) ? "CRC OK" : "OK");

        if(ev->flags & 2)
        {
          q = i2c_str(t, "should be ", t + 23);
          i2ct_num(q, ev->chk & 0xFF, 8, scope_i2c_fmt_data);
          display_set_fg_color(DEC_ERR_COLOR);     //v1.01b9: errors in yellow, not red
          i2ct_txt(I2CT_X_INFO + 120, y + 2, t);
        }
      }
      else
      {
        //LIN byte: SYNC, PID (the ID shown), DATA, CHECKSUM
        static const char *const role[4] = { "SYNC", "PID", "DATA", "CHECK" };
        uint32 err = ev->flags & 0x1E;

        display_set_fg_color((ev->addr == 1) ? ORANGE_COLOR : (ev->addr == 3) ? 0x00C080FF : (ev->addr == 0) ? LIGHTGREY_COLOR : 0x0060B0FF);
        i2ct_txt(I2CT_X_EVENT, y + 2, (int8 *)role[ev->addr & 3]);

        if(ev->addr == 1)
        {
          //q = i2c_str(t, "ID ", t + 23);
          //i2ct_num(q, ev->value & 0x3F, 6, scope_i2c_fmt_data);
          lin_pid_text(t, ev->value, t + 23);     //v1.01d6: + the PID byte, in the PID format
        }
        else
          i2ct_num(t, ev->value, 8, scope_i2c_fmt_data);

        i2ct_txt(I2CT_X_VALUE, y + 2, t);

        display_set_fg_color(err ? DEC_ERR_COLOR : GREEN_COLOR);     //v1.01b9: errors in yellow, not red
        i2ct_txt(I2CT_X_ACK, y + 2, (ev->flags & 2) ? "Frame" : (ev->flags & 4) ? "Not 55" : (ev->flags & 8) ? "Parity" :
                                       (ev->flags & 16) ? "Bad sum" : "OK");

        if(ev->addr == 3)
        {
          //display_set_fg_color(WHITE_COLOR);
          //i2ct_txt(I2CT_X_INFO, y + 2, (ev->a10 == 2) ? "enhanced" : (ev->a10 == 1) ? "classic" : "");
          //v1.01b4: right: which sum (LIN 1.x classic, 2.x enhanced); wrong: the right one(s) for the chosen version
          char lt[48];

          lin_check_text(lt, ev);

          if(scope_lin_chip == 1)     //v1.01d7: Off (raw frames): no Info
            lt[0] = 0;

          display_set_fg_color((ev->flags & 16) ? DEC_ERR_COLOR : WHITE_COLOR);     //v1.01b9: errors in yellow, not red
          i2ct_txt(I2CT_X_INFO, y + 2, lt);
        }
        else if(i2ct_info[top + r][0])     //v1.01d2: the frame name / values of the file of \chips\lin
        {
          display_set_fg_color(WHITE_COLOR);
          i2ct_info_text(y, i2ct_info[top + r]);
        }

        continue;
      }

      if(i2ct_info[top + r][0])
      {
        display_set_fg_color(WHITE_COLOR);
        //i2ct_txt(I2CT_X_INFO, y + 2, i2ct_info[top + r]);
        i2ct_info_text(y, i2ct_info[top + r]);     //v1.01c6: long texts in font_2
      }

      continue;
    }

    //v1.01e0: a UART line: TX / RX, its bytes, the status, the text (ASCII or HEX)
    if(ev->type == DEC_EV_UARTMSG)
    {
      display_set_fg_color(LIGHTGREY_COLOR);
      display_draw_horz_line(y, 4, 4 + I2CT_W - 1);
      display_set_fg_color(WHITE_COLOR);
      scope_print_decimal(t, i2ct_trn[top + r], 0, 0);
      i2ct_txt(I2CT_X_NUM, y + 2, t);
      display_set_fg_color(LIGHTGREY_COLOR);
      i2c_time_text(t, ev->i0);
      i2ct_txt(I2CT_X_TIME, y + 2, t);
      display_set_fg_color((ev->line ^ scope_dec_swap) ? CHANNEL2_COLOR : CHANNEL1_COLOR);
      i2ct_txt(I2CT_X_EVENT, y + 2, ev->line ? "RX" : "TX");
      i2c_str(scope_print_decimal(t, ev->v16, 0, 0), (ev->v16 == 1) ? " byte" : " bytes", t + 23);
      display_set_fg_color(0x0060B0FF);
      i2ct_txt(I2CT_X_VALUE, y + 2, t);
      display_set_fg_color(ev->flags ? DEC_ERR_COLOR : GREEN_COLOR);
      i2ct_txt(I2CT_X_ACK, y + 2, (ev->flags & 2) ? "Frame" : (ev->flags & 1) ? "Parity" : "OK");
      display_set_fg_color(WHITE_COLOR);
      i2ct_info_text(y, i2ct_info[top + r]);
      continue;
    }

    //v1.01b1: the rows of UART and SPI
    if((ev->type == DEC_EV_UART) || (ev->type == DEC_EV_SPIFRAME) || (ev->type == DEC_EV_SPIWORD))
    {
      if(ev->type != DEC_EV_SPIWORD)
      {
        if(ev->type == DEC_EV_SPIFRAME)
        {
          display_set_fg_color(LIGHTGREY_COLOR);
          display_draw_horz_line(y, 4, 4 + I2CT_W - 1);
        }

        display_set_fg_color(WHITE_COLOR);
        scope_print_decimal(t, i2ct_trn[top + r], 0, 0);
        i2ct_txt(I2CT_X_NUM, y + 2, t);
      }

      display_set_fg_color(LIGHTGREY_COLOR);
      i2c_time_text(t, ev->i0);
      i2ct_txt(I2CT_X_TIME, y + 2, t);

      if(ev->type == DEC_EV_SPIFRAME)
      {
        display_set_fg_color(GREEN_COLOR);
        i2ct_txt(I2CT_X_EVENT, y + 2, "FRAME");
        continue;
      }

      if(ev->type == DEC_EV_UART)
      {
        display_set_fg_color((ev->line ^ scope_dec_swap) ? CHANNEL2_COLOR : CHANNEL1_COLOR);
        i2ct_txt(I2CT_X_EVENT, y + 2, ev->line ? "RX" : "TX");
        i2ct_num(t, ev->v16, scope_uart_7bit ? 7 : 8, scope_i2c_fmt_data);
        display_set_fg_color(0x0060B0FF);
        i2ct_txt(I2CT_X_VALUE, y + 2, t);

        display_set_fg_color(ev->flags ? DEC_ERR_COLOR : GREEN_COLOR);     //v1.01b9: errors in yellow, not red
        i2ct_txt(I2CT_X_ACK, y + 2, (ev->flags & 2) ? "Frame" : (ev->flags & 1) ? "Parity" : "OK");

        //The character (printable ASCII)
        t[0] = ((ev->v16 >= 32) && (ev->v16 < 127)) ? (char)ev->v16 : '.';
        t[1] = 0;
        display_set_fg_color(WHITE_COLOR);
        i2ct_txt(I2CT_X_INFO, y + 2, t);
        continue;
      }

      //SPI word
      display_set_fg_color(0x0060B0FF);
      i2ct_txt(I2CT_X_EVENT, y + 2, "WORD");
      i2ct_num(t, ev->v16, scope_spi_16 ? 16 : 8, scope_i2c_fmt_data);
      i2ct_txt(I2CT_X_VALUE, y + 2, t);

      if(ev->flags & 1)
      {
        q = scope_print_decimal(t, ev->a10, 0, 0);
        i2c_str(q, " bits", t + 23);
        display_set_fg_color(DEC_ERR_COLOR);     //v1.01b9: errors in yellow, not red
        i2ct_txt(I2CT_X_ACK, y + 2, t);
      }
      else
      {
        display_set_fg_color(GREEN_COLOR);
        i2ct_txt(I2CT_X_ACK, y + 2, "OK");
      }

      //v1.01c2: the chip's command / address / values
      if(i2ct_info[top + r][0])
      {
        display_set_fg_color(WHITE_COLOR);
        //i2ct_txt(I2CT_X_INFO, y + 2, i2ct_info[top + r]);
        i2ct_info_text(y, i2ct_info[top + r]);     //v1.01c6: long texts in font_2
      }

      continue;
    }

    if(ev->type == I2C_EV_START)
    {
      display_set_fg_color(LIGHTGREY_COLOR);
      display_draw_horz_line(y, 4, 4 + I2CT_W - 1);
      display_set_fg_color(WHITE_COLOR);
      q = scope_print_decimal(t, i2ct_trn[top + r], 0, 0);
      *q = 0;
      i2ct_txt(I2CT_X_NUM, y + 2, t);
    }

    display_set_fg_color(LIGHTGREY_COLOR);
    i2c_time_text(t, ev->i0);
    i2ct_txt(I2CT_X_TIME, y + 2, t);

    switch(ev->type)
    {
      case I2C_EV_START:
        display_set_fg_color(GREEN_COLOR);
        i2ct_txt(I2CT_X_EVENT, y + 2, "START");
        break;

      case I2C_EV_RESTART:
        display_set_fg_color(YELLOW_COLOR);
        i2ct_txt(I2CT_X_EVENT, y + 2, "Sr");
        break;

      case I2C_EV_STOP:
        display_set_fg_color(ORANGE_COLOR);     //v1.01c0: STOP orange
        i2ct_txt(I2CT_X_EVENT, y + 2, "STOP");
        break;

      default:
        //Value as in the labels: a 10 bit address on its second byte, "10b" on the first
        //v1.01a5: addresses and data each in their own format (HEX / DEC / BIN)
        if(ev->addr == 2)
        {
          q = i2ct_num(t, ev->a10, 10, scope_i2c_fmt_addr);
          *q++ = ' '; *q++ = 'W'; *q = 0;
        }
        else if(ev->addr && ev->a10 && scope_i2c_addr10)
        {
          q = t;
          *q++ = '1'; *q++ = '0'; *q++ = 'b'; *q++ = ' ';
          *q++ = (ev->value & 1) ? 'R' : 'W';
          *q = 0;
        }
        else if(ev->addr)
        {
          q = i2ct_num(t, ev->value >> 1, 7, scope_i2c_fmt_addr);
          *q++ = ' ';
          *q++ = (ev->value & 1) ? 'R' : 'W';
          *q = 0;
        }
        else
          i2ct_num(t, ev->value, 8, scope_i2c_fmt_data);

        display_set_fg_color(ev->addr ? ORANGE_COLOR : 0x0060B0FF);
        i2ct_txt(I2CT_X_EVENT, y + 2, ev->addr ? "ADDR" : "DATA");
        i2ct_txt(I2CT_X_VALUE, y + 2, t);

        display_set_fg_color(ev->ack ? GREEN_COLOR : dec_i2c_nack_normal(top + r) ? YELLOW_COLOR : DEC_ERR_COLOR);     //v1.01c0: the normal NACK yellow
        i2ct_txt(I2CT_X_ACK, y + 2, ev->ack ? "ACK" : "NACK");

        //v1.01a4: the chip / register
        if(i2ct_info[top + r][0])
        {
          display_set_fg_color(WHITE_COLOR);
          //i2ct_txt(I2CT_X_INFO, y + 2, i2ct_info[top + r]);
          i2ct_info_text(y, i2ct_info[top + r]);     //v1.01c6: long texts in font_2
        }
        break;
    }
  }

  //v1.01b4: the row found by Next framed in yellow
  if((i2ct_mark >= (int32)top) && (i2ct_mark < (int32)(top + I2CT_ROWS)))
  {
    display_set_fg_color(YELLOW_COLOR);
    display_draw_rect(4, I2CT_Y0 + ((i2ct_mark - (int32)top) * I2CT_ROW_H), I2CT_W - 1, I2CT_ROW_H - 1);
  }

  //v1.01b8: the second tapped row in light blue
  if((i2ct_mark2 >= (int32)top) && (i2ct_mark2 < (int32)(top + I2CT_ROWS)))
  {
    display_set_fg_color(0x0040E0FF);
    display_draw_rect(4, I2CT_Y0 + ((i2ct_mark2 - (int32)top) * I2CT_ROW_H), I2CT_W - 1, I2CT_ROW_H - 1);
  }

  //Scroll bar: the part in view
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(708, I2CT_Y0, 8, I2CT_ROWS * I2CT_ROW_H);

  if(i2c_nev > I2CT_ROWS)
  {
    bh = (I2CT_ROWS * I2CT_ROWS * I2CT_ROW_H) / i2c_nev;
    if(bh < 12) bh = 12;
    by = I2CT_Y0 + (int32)((top * ((I2CT_ROWS * I2CT_ROW_H) - bh)) / (i2c_nev - I2CT_ROWS));
    display_set_fg_color(LIGHTGREY_COLOR);
    display_fill_rect(708, by, 8, bh);
  }

  //display_set_fg_color(LIGHTGREY1_COLOR);
  //display_text(10, 460, "Drag up / down to scroll");
  i2ct_frame_end(ntr, tnoun, top, I2CT_ROWS, i2c_nev);     //v1.01d6: the table's edge, the bottom band

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01b4: in the List: Next (jump to the next NACK / error, the row framed in yellow), Save (the List as a text file in
//\decoder\ on the SD card: a header and a comma separated table, opens in a spreadsheet too) and Load (a saved List
//chosen from \decoder\ and shown on the scope). And a list to pick from (dragged with the finger, a tap takes a row),
//used for the baud rates of the decoder window too.
//#define DEC_FOLDER      "\\decoder"
#define DEC_FOLDER      "\\protocol_log"     //v1.01e1: was \\decoder
#define DEC_MAX_FILES   100
//#define DEC_FNAME       36
#define DEC_FNAME       48     //v1.01d8: with the protocol's sub folder ("ws2812\")
//v1.01d8: Save into \decoder\<protocol> (made when missing), as the folders of \chips; Load reads the protocol's own
//folder first, then the folders of the other protocols (the older files right in \decoder are not read)
static const char *const dec_sub[DEC_PROTOS] = { "i2c", "uart", "spi", "ow", "lin", "can", "dmx", "ws2812", "ir" };
#define DEC_TXT_SIZE    65536
#define DEC_TXT_LINES   2048

static void i2cw_cbutton(int32 x, int32 y, int32 w, const char *text, uint32 fill, uint32 color);

static FIL    dec_fp;
static char   dec_files[DEC_MAX_FILES][DEC_FNAME];
static uint32 dec_nfiles;
static char   dec_txt[DEC_TXT_SIZE];
static uint32 dec_txt_line[DEC_TXT_LINES];
static uint32 dec_txt_n;

//A NACK or an error on the row (event) e
static uint32 dec_ev_error(uint32 e)
{
  const I2CEVENT *ev = &i2c_ev[e];

  switch(ev->type)
  {
    //case I2C_EV_BYTE:     return(!ev->ack && !dec_i2c_nack_normal(e));     //v1.01b9: not the NACK after the last byte read
    case I2C_EV_BYTE:     return(!ev->ack);     //v1.01c0: every NACK again (filter, Next NACK, count); the normal one in yellow
    case DEC_EV_UART:     return(ev->flags & 3);
    case DEC_EV_UARTMSG:  return(ev->flags & 3);     //v1.01e0
    case DEC_EV_SPIWORD:  return(ev->flags & 1);
    case DEC_EV_OWRESET:  return(!(ev->flags & 1));
    case DEC_EV_OWBYTE:   return(ev->flags & 2);
    case DEC_EV_LINBYTE:  return(ev->flags & 0x1E);
    case DEC_EV_CANFIELD: return(ev->flags & CAN_FL_ERRORS);     //v1.01c8
    case DEC_EV_DMXBREAK:                                         //v1.01c9
    case DEC_EV_DMXSLOT:  return(ev->flags & DMX_FL_ERRORS);
    case DEC_EV_WSLED:    return(ev->flags & WS_FL_PART);         //v1.01d2: a short RESET is not an error
    case DEC_EV_IRFRAME:  return(ev->flags & IR_FL_ERRORS);       //v1.01d7: a repeat is not an error
  }

  return(0);
}

//The next row with an error after the row from (wraps round), -1 none
static int32 dec_next_error(int32 from)
{
  uint32 k, e;

  for(k = 1; k <= i2c_nev; k++)
  {
    e = (uint32)(from + (int32)k + (int32)i2c_nev) % i2c_nev;

    if(dec_ev_error(e))
      return((int32)e);
  }

  return(-1);
}

#if 0     //v1.01b4: replaced by i2ct_pbutton in v1.01b5
//A button of the List's right column (76 x 48), two lines centred
static void i2ct_rbutton(int32 y, const char *l1, const char *l2, uint32 fill, uint32 text)
{
  display_set_fg_color(fill);
  display_fill_rounded_rect(720, y, 76, 48, 3);
  display_set_fg_color(text);
  display_set_font(&font_3);
  display_text(758 - ((int32)scope_text_width(l1) / 2), y + 5, (int8 *)l1);
  display_text(758 - ((int32)scope_text_width(l2) / 2), y + 25, (int8 *)l2);
}
#endif

//The six columns of a row as text (#, Time, Event, Value, Ack, Info), as the table shows them
#define DEC_FIELD   72     //v1.01c6: a text field of a saved row (was 48)

//static void dec_row_fields(uint32 e, char f[6][48])
static void dec_row_fields(uint32 e, char f[6][DEC_FIELD])     //v1.01c6: fields of 72 (the Info whole)
{
  static const char *const linrole[4] = { "SYNC", "PID", "DATA", "CHECK" };
  const I2CEVENT *ev = &i2c_ev[e];
  char  *q;
  uint32 k;

  for(k = 0; k < 6; k++)
    f[k][0] = 0;

  //if((ev->type == I2C_EV_START) || (ev->type == DEC_EV_SPIFRAME) || (ev->type == DEC_EV_UART) ||
  //   (ev->type == DEC_EV_OWRESET) || (ev->type == DEC_EV_LINBREAK))
  if(dec_ev_trn_start(ev->type))     //v1.01c8: + CAN SOF
    scope_print_decimal(f[0], i2ct_trn[e], 0, 0);

  i2c_time_text(f[1], ev->i0);

  switch(ev->type)
  {
    case I2C_EV_START:    i2c_str(f[2], "START", f[2] + 47); break;
    case I2C_EV_RESTART:  i2c_str(f[2], "Sr", f[2] + 47);    break;
    case I2C_EV_STOP:     i2c_str(f[2], "STOP", f[2] + 47);  break;

    case I2C_EV_BYTE:
      if(ev->addr == 2)
      {
        q = i2ct_num(f[3], ev->a10, 10, scope_i2c_fmt_addr);
        i2c_str(q, " W", f[3] + 47);
      }
      else if(ev->addr && ev->a10 && scope_i2c_addr10)
        i2c_str(f[3], (ev->value & 1) ? "10b R" : "10b W", f[3] + 47);
      else if(ev->addr)
      {
        q = i2ct_num(f[3], ev->value >> 1, 7, scope_i2c_fmt_addr);
        i2c_str(q, (ev->value & 1) ? " R" : " W", f[3] + 47);
      }
      else
        i2ct_num(f[3], ev->value, 8, scope_i2c_fmt_data);

      i2c_str(f[2], ev->addr ? "ADDR" : "DATA", f[2] + 47);
      i2c_str(f[4], ev->ack ? "ACK" : "NACK", f[4] + 47);
      i2c_str(f[5], i2ct_info[e], f[5] + DEC_FIELD - 1);     //v1.01c6: the Info whole
      break;

    case DEC_EV_UART:
      i2c_str(f[2], ev->line ? "RX" : "TX", f[2] + 47);
      i2ct_num(f[3], ev->v16, scope_uart_7bit ? 7 : 8, scope_i2c_fmt_data);
      i2c_str(f[4], (ev->flags & 2) ? "Frame" : (ev->flags & 1) ? "Parity" : "OK", f[4] + 47);
      f[5][0] = ((ev->v16 >= 32) && (ev->v16 < 127)) ? (char)ev->v16 : '.';
      f[5][1] = 0;
      break;

    //v1.01e0: a UART line
    case DEC_EV_UARTMSG:
      i2c_str(f[2], ev->line ? "RX" : "TX", f[2] + 47);
      i2c_str(scope_print_decimal(f[3], ev->v16, 0, 0), (ev->v16 == 1) ? " byte" : " bytes", f[3] + 47);
      i2c_str(f[4], (ev->flags & 2) ? "Frame" : (ev->flags & 1) ? "Parity" : "OK", f[4] + 47);
      i2c_str(f[5], i2ct_info[e], f[5] + DEC_FIELD - 1);
      break;

    case DEC_EV_SPIFRAME: i2c_str(f[2], "FRAME", f[2] + 47); break;

    case DEC_EV_SPIWORD:
      i2c_str(f[5], i2ct_info[e], f[5] + DEC_FIELD - 1);     //v1.01c2 (v1.01c6: whole)
      i2c_str(f[2], "WORD", f[2] + 47);
      i2ct_num(f[3], ev->v16, scope_spi_16 ? 16 : 8, scope_i2c_fmt_data);

      if(ev->flags & 1)
      {
        q = scope_print_decimal(f[4], ev->a10, 0, 0);
        i2c_str(q, " bits", f[4] + 47);
      }
      else
        i2c_str(f[4], "OK", f[4] + 47);
      break;

    case DEC_EV_OWRESET:
      i2c_str(f[2], "RESET", f[2] + 47);
      i2c_str(f[4], (ev->flags & 1) ? "Presence" : "No presence", f[4] + 47);
      break;

    case DEC_EV_OWBYTE:
      i2c_str(f[2], "BYTE", f[2] + 47);
      i2ct_num(f[3], ev->value, 8, scope_i2c_fmt_data);
      i2c_str(f[4], (ev->flags & 2) ? "Bad CRC" : (ev->flags & 4) ? "CRC OK" : "OK", f[4] + 47);
      q = i2c_str(f[5], i2ct_info[e], f[5] + DEC_FIELD - 24);     //v1.01c6: longer, room for " should be " and a BIN value

      if(ev->flags & 2)
      {
        q = i2c_str(q, " should be ", f[5] + DEC_FIELD - 13);
        i2ct_num(q, ev->chk & 0xFF, 8, scope_i2c_fmt_data);
      }
      break;

    case DEC_EV_LINBREAK: i2c_str(f[2], "BREAK", f[2] + 47); break;

    case DEC_EV_LINBYTE:
      i2c_str(f[2], linrole[ev->addr & 3], f[2] + 47);

      if(ev->addr == 1)
      {
        //q = i2c_str(f[3], "ID ", f[3] + 47);
        //i2ct_num(q, ev->value & 0x3F, 6, scope_i2c_fmt_data);
        lin_pid_text(f[3], ev->value, f[3] + 47);     //v1.01d6
      }
      else
        i2ct_num(f[3], ev->value, 8, scope_i2c_fmt_data);

      i2c_str(f[4], (ev->flags & 2) ? "Frame" : (ev->flags & 4) ? "Not 55" : (ev->flags & 8) ? "Parity" : (ev->flags & 16) ? "Bad sum" : "OK", f[4] + 47);

      if((ev->addr == 3) && (scope_lin_chip != 1))     //v1.01d7: not with Off (raw frames)
        lin_check_text(f[5], ev);
      else if(ev->addr == 3)
        ;
      else
        i2c_str(f[5], i2ct_info[e], f[5] + DEC_FIELD - 1);     //v1.01d2: the frame / values of the LIN file
      break;

    //v1.01d2: WS2812
    case DEC_EV_WSRESET:
      i2c_str(f[2], "RESET", f[2] + 47);
      i2c_str(f[4], (ev->flags & WS_FL_SHORT) ? "Short" : "OK", f[4] + 47);
      i2c_str(f[5], i2ct_info[e], f[5] + DEC_FIELD - 1);
      break;

    case DEC_EV_WSLED:
      scope_print_decimal(i2c_str(f[2], "LED ", f[2] + 47), ev->chk, 0, 0);
      ws_value_text(f[3], ev, scope_i2c_fmt_data);
      i2c_str(f[4], (ev->flags & WS_FL_PART) ? "Part" : "OK", f[4] + 47);
      i2c_str(f[5], i2ct_info[e], f[5] + DEC_FIELD - 1);
      break;

    //v1.01c9: DMX
    case DEC_EV_DMXBREAK:
    case DEC_EV_DMXSLOT:
      dmx_row_text(f[2], ev, 0);

      if(ev->type == DEC_EV_DMXSLOT)
        i2ct_num(f[3], ev->value, 8, scope_i2c_fmt_data);

      i2c_str(f[4], dmx_status_text(ev), f[4] + 47);
      i2c_str(f[5], i2ct_info[e], f[5] + DEC_FIELD - 1);
      break;

    //v1.01d7: IR (the Value "address command" with a space)
    case DEC_EV_IRFRAME:
    case DEC_EV_IRPULSE:
    case DEC_EV_IRBURST:
    case DEC_EV_IRSPACE:     //v1.01d8
      i2c_str(f[2], ir_ev_name(ev), f[2] + 47);
      ir_value_text(f[3], ev, " ");
      i2c_str(f[4], ir_status_text(ev), f[4] + 47);
      ir_info_text(f[5], e);     //v1.01d8
      break;

    //v1.01c8: CAN
    case DEC_EV_CANSOF: i2c_str(f[2], "SOF", f[2] + 47); break;

    case DEC_EV_CANFIELD:
    {
      static const char *const canrole[6] = { "ID", "DLC", "DATA", "CRC", "ACK", "ERROR" };

      i2c_str(f[2], canrole[(ev->addr < 6) ? ev->addr : 5], f[2] + 47);
      can_value_text(f[3], ev);
      i2c_str(f[4], can_status_text(ev), f[4] + 47);
      i2c_str(f[5], i2ct_info[e], f[5] + DEC_FIELD - 1);
      break;
    }
  }
}

static void dec_put(const char *s)
{
  UINT   bw;
  uint32 n = 0;

  while(s[n])
    n++;

  if(n)
    f_write(&dec_fp, s, n, &bw);
}

//A header line "name: value"
static void dec_put2(const char *name, const char *value)
{
  dec_put(name);
  dec_put(": ");
  dec_put(value);
  dec_put("\r\n");
}

//A CSV field: in quotes when it holds a comma or a quote (a quote doubled)
static void dec_put_field(const char *s, uint32 last)
{
  char   b[100], *p = b;
  uint32 q = 0, i;

  for(i = 0; s[i]; i++)
    if((s[i] == ',') || (s[i] == '"'))
      q = 1;

  if(q) *p++ = '"';

  for(i = 0; s[i] && (p < (b + 94)); i++)
  {
    if(s[i] == '"')
      *p++ = '"';

    *p++ = s[i];
  }

  if(q) *p++ = '"';

  if(last) { *p++ = '\r'; *p++ = '\n'; }
  else     *p++ = ',';

  *p = 0;
  dec_put(b);
}

//v1.01c3: a field of the .csv file next to the saved List: separator ';', in quotes when it holds a ';' or a quote
static void dec_put_csv_field(const char *s, uint32 last)
{
  char   b[100], *p = b;
  uint32 q = 0, i;

  for(i = 0; s[i]; i++)
    if((s[i] == ';') || (s[i] == '"'))
      q = 1;

  if(q) *p++ = '"';

  for(i = 0; s[i] && (p < (b + 94)); i++)
  {
    if(s[i] == '"')
      *p++ = '"';

    *p++ = s[i];
  }

  if(q) *p++ = '"';

  if(last) { *p++ = '\r'; *p++ = '\n'; }
  else     *p++ = ';';

  *p = 0;
  dec_put(b);
}

//v1.01b8: the date and time of the clock chip as YYYYMMDD_HHMMSS (read once per save), returns the end
static uint8 dec_rtc[7];

static char *dec_rtc_stamp(char *p)
{
  static const uint8 order[6] = { 6, 5, 4, 2, 1, 0 };     //year, month, date, hours, minutes, seconds
  uint32 k;

  *p++ = '2';
  *p++ = '0';

  for(k = 0; k < 6; k++)
  {
    uint8 v = dec_rtc[order[k]] & ((order[k] == 2) ? 0x3F : (order[k] == 5) ? 0x1F : (order[k] == 4) ? 0x3F : 0x7F);

    if(k == 3)
      *p++ = '_';

    *p++ = '0' + ((v >> 4) & 15);
    *p++ = '0' + (v & 15);
  }

  *p = 0;
  return(p);
}

//v1.01b8: the short name of the chip for the file name: the chosen one, or with Auto the only chip the addresses of
//the record belong to; 0 none
static const char *dec_file_chip(void)
{
  uint32 e;
  int32  c, one = -1;

  if(scope_i2c_chip >= 2)
    return(i2c_choice_short());

  if(scope_i2c_chip != 0)
    return(0);

  for(e = 0; e < i2c_nev; e++)
  {
    if((i2c_ev[e].type != I2C_EV_BYTE) || (i2c_ev[e].addr != 1))
      continue;

    c = i2cd_for(i2c_ev[e].value >> 1);

    if(c < 0)
      continue;

    if((one >= 0) && (c != one))
      return(0);

    one = c;
  }

  return((one >= 0) ? i2cd[one].shortn : 0);
}

//The List into \decoder\<protocol>[_<chip>]_<YYYYMMDD_HHMMSS or nnn>.txt; the status text says how it went
//v1.01d1: the fields of a Watch row for Save (key, last value, info, count, captures ago)
static void watch_row_fields(uint32 w, char f[6][DEC_FIELD])
{
  watch_key_text(f[0], dec_watch[w].key);
  *i2c_str(f[1], dec_watch[w].val, f[1] + DEC_FIELD - 1) = 0;
  *i2c_str(f[2], dec_watch[w].info, f[2] + DEC_FIELD - 1) = 0;
  *scope_print_decimal(f[3], (int32)dec_watch[w].count, 0, 0) = 0;
  *scope_print_decimal(f[4], (int32)(dec_capture_seq - dec_watch[w].seen), 0, 0) = 0;
  f[5][0] = 0;
}

static void dec_list_save(void)
{
  static const char *const chname[DEC_PROTOS][2] =
  {
    { "SDA = CH1  SCL = CH2", "SDA = CH2  SCL = CH1" }, { "TX = CH1  RX = CH2", "TX = CH2  RX = CH1" },
    { "SCLK = CH1  data = CH2", "SCLK = CH2  data = CH1" }, { "line on CH1", "line on CH2" }, { "line on CH1", "line on CH2" },
    { "line on CH1", "line on CH2" },    //v1.01c3: CAN
    { "line on CH1", "line on CH2" },    //v1.01c9: DMX
    { "DIN on CH1", "DIN on CH2" },      //v1.01d2: WS2812
    { "IR receiver on CH1", "IR receiver on CH2" }     //v1.01d7
  };
  static const char *const parname[3] = { "N", "E", "O" };
  static const char *const linver[3] = { "Auto", "LIN 1.x (classic)", "LIN 2.x (enhanced)" };
  //char   path[64], t[96], *p, f[6][48];
  char   path[64], t[96], *p, f[6][DEC_FIELD];     //v1.01c6
  uint32 pr = scope_dec_proto % DEC_PROTOS, num, i, e, sr = scopesettings.samplerate;
  FRESULT res = FR_OK;

  f_mkdir(DEC_FOLDER);
  p = i2c_str(i2c_str(path, DEC_FOLDER "\\", path + 63), dec_sub[pr], path + 63);     //v1.01d8: \decoder\<protocol>
  (void)p;
  f_mkdir(path);

  //v1.01b8: the time for the name
  if(onoffRTC)
    //tp_i2c_read_data(RTC_DEVICE_ADDR, 0x00, dec_rtc, 7);
    rtc_read_regs(dec_rtc);     //v1.01c3: without a chip the time variables

  for(num = 1; num < 1000; num++)
  {
    //p = i2c_str(path, DEC_FOLDER "\\", path + 63);
    p = i2c_str(i2c_str(i2c_str(path, DEC_FOLDER "\\", path + 63), dec_sub[pr], path + 63), "\\", path + 63);     //v1.01d8
    p = i2c_str(p, dec_names[pr], path + 63);

    //if((pr == DEC_I2C) && (scope_i2c_chip >= 2))
    //v1.01b8: the chosen chip, or with Auto the one chip found for the addresses of the record
    if((pr == DEC_I2C) && dec_file_chip())
    {
      const char *c = dec_file_chip();

      *p++ = '_';

      //Only letters and digits in the name of the file
      for(i = 0; c[i] && (i < 7); i++)
        *p++ = (((c[i] >= '0') && (c[i] <= '9')) || ((c[i] >= 'A') && (c[i] <= 'Z')) || ((c[i] >= 'a') && (c[i] <= 'z'))) ? c[i] : '-';
    }

    //v1.01d1: the Watch table
    if(dec_watch_view)
      p = i2c_str(p, "_WATCH", path + 63);

    *p++ = '_';

    //v1.01b8: with the clock on (Settings > Clock, time stamp in files) the date and time instead of the number
    if(onoffRTC && (num == 1))
      p = dec_rtc_stamp(p);
    else
    {
      if(onoffRTC)
      {
        //The same second twice: _002 ...
        p = dec_rtc_stamp(p);
        *p++ = '_';
      }

      *p++ = '0' + ((num / 100) % 10);
      *p++ = '0' + ((num / 10) % 10);
      *p++ = '0' + (num % 10);
    }

    i2c_str(p, ".txt", path + 63);

    res = f_open(&dec_fp, path, FA_CREATE_NEW | FA_WRITE);

    if(res != FR_EXIST)
      break;
  }

  if(res != FR_OK)
  {
    i2c_str(i2ct_status, "Save failed", i2ct_status + 47);
    return;
  }

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  //The header
  //dec_put2("Decoder list", VERSION_STRING);
  dec_put2(dec_watch_view ? "Decoder watch" : "Decoder list", VERSION_STRING);     //v1.01d1
  dec_put2("Protocol", dec_names[pr]);
  dec_put2("Channels", chname[pr][scope_dec_swap ? 1 : 0]);

  if(pr == DEC_I2C)
  {
    dec_put2("Addresses", scope_i2c_addr10 ? "10 bit" : "7 bit");
    //dec_put2("Chip", (scope_i2c_chip >= 2) ? i2cd_chosen : i2c_choice_short());
    //v1.01c3: i2cd_chosen holds the SHORT name now: the NAME of the chip as before
    dec_put2("Chip", ((scope_i2c_chip >= 2) && ((uint32)(scope_i2c_chip - 2) < i2cd_n)) ? i2cd[scope_i2c_chip - 2].name : i2c_choice_short());
  }
  else if(pr == DEC_UART)
  {
    p = scope_print_decimal(t, uart_bauds[scope_uart_baud % UART_BAUDS], 0, 0);
    p = i2c_str(p, " baud ", t + 95);
    *p++ = scope_uart_7bit ? '7' : '8';
    p = i2c_str(p, parname[scope_uart_parity % 3], t + 95);
    *p++ = scope_uart_stop2 ? '2' : '1';
    i2c_str(p, scope_uart_inv ? " inverted" : " normal", t + 95);
    dec_put2("UART", t);
  }
  else if(pr == DEC_SPI)
  {
    p = i2c_str(t, "mode ", t + 95);
    *p++ = '0' + (scope_spi_mode & 3);
    p = i2c_str(p, scope_spi_lsb ? " LSB first " : " MSB first ", t + 95);
    i2c_str(p, scope_spi_16 ? "16 bit" : "8 bit", t + 95);
    dec_put2("SPI", t);
  }
  else if(pr == DEC_1WIRE)
    dec_put2("Speed", scope_ow_overdrive ? "Overdrive" : "Standard");
  //else
  else if(pr == DEC_LIN)     //v1.01c3: CAN has no settings yet
  {
    p = scope_print_decimal(t, lin_bauds[scope_lin_baud % LIN_BAUDS], 0, 0);
    i2c_str(p, " baud", t + 95);
    dec_put2("LIN", t);
    dec_put2("Version", linver[scope_lin_ver % 3]);
  }
  else if(pr == DEC_CAN)     //v1.01c8
  {
    p = scope_print_decimal(t, can_bauds[scope_can_baud % CAN_BAUDS], 0, 0);
    i2c_str(p, scope_can_inv ? " bit/s, CAN_H" : " bit/s, RX / TX", t + 95);
    dec_put2("CAN", t);
    //v1.01c9: the FD data rate
    p = scope_print_decimal(t, can_dbauds[scope_can_dbaud % CAN_DBAUDS], 0, 0);
    i2c_str(p, " bit/s (frames with BRS)", t + 95);
    dec_put2("FD data rate", t);
    dec_put2("Chip", xc_choice_short());
  }
  else if(pr == DEC_DMX)     //v1.01c9
  {
    dec_put2("DMX512", scope_dmx_inv ? "250000 bit/s 8N2, inverted" : "250000 bit/s 8N2");
    dec_put2("Fixture", xc_choice_short());
  }
  else if(pr == DEC_WS)      //v1.01d2
    dec_put2("Order", ws_order_names[scope_ws_order % WS_ORDERS]);
  else if(pr == DEC_IR)      //v1.01d7
  {
    //dec_put2("IR protocol", ir_choice_name(scope_ir_proto, t));
    //v1.01d8: the protocol and the remote control (of the files)
    dec_put2("IR protocol", (scope_ir_proto == 0) ? "Auto (by the leader)" : (scope_ir_proto == 1) ? "Off (mark / space lengths)" : ir_pname(scope_ir_proto));
    dec_put2("IR remote", (scope_ir_rem == 0) ? "Auto (by the address)" : (scope_ir_rem == 1) ? "Off" :
                          ((uint32)(scope_ir_rem - 2) < irr_n) ? irr[scope_ir_rem - 2].name : ir_rem_chosen);
  }

  if(scope_i2c_thr_auto)
    dec_put2("Threshold", "Auto 50 %");
  else
  {
    p = i2c_str(t, "CH1 ", t + 95);
    p = scope_print_decimal(p, scope_i2c_thr_mv[0], 0, 0);
    p = i2c_str(p, " mV  CH2 ", t + 95);
    p = scope_print_decimal(p, scope_i2c_thr_mv[1], 0, 0);
    i2c_str(p, " mV", t + 95);
    dec_put2("Threshold", t);
  }

  p = scope_print_decimal(t, sample_rate[sr], 0, 0);
  i2c_str(p, " Sa/s", t + 95);
  dec_put2("Sample rate", t);

  if(scopesettings.waveviewmode)
    dec_put2("Wave", viewfilename);

  //scope_print_decimal(t, i2c_nev, 0, 0);
  scope_print_decimal(t, dec_watch_view ? dec_watch_n : i2c_nev, 0, 0);     //v1.01d1
  dec_put2("Rows", t);
  dec_put("\r\n");

  //The table
  //v1.01d1: or the Watch table (5 columns)
  if(dec_watch_view)
  {
    dec_put("Key,Last value,Info,Count,Age\r\n");

    for(e = 0; e < dec_watch_n; e++)
    {
      watch_row_fields(e, f);

      for(i = 0; i < 5; i++)
        dec_put_field(f[i], i == 4);
    }
  }
  else
  {
  dec_put("#,Time,Event,Value,Ack,Info\r\n");

  for(e = 0; e < i2c_nev; e++)
  {
    //v1.01e6: the progress in the box
    if(!(e & 31))
      scope_busy_progress(e, i2c_nev);

    dec_row_fields(e, f);

    for(i = 0; i < 6; i++)
      dec_put_field(f[i], i == 5);
  }
  }

  f_close(&dec_fp);

  p = i2c_str(i2ct_status, "Saved ", i2ct_status + 47);
  i2c_str(p, path + sizeof(DEC_FOLDER), i2ct_status + 47);

  //v1.01c3: the table once more as a .csv file with the same name (separator ';', no header lines) for a spreadsheet
  for(i = 0; path[i]; i++);

  //if((i > 4) && (path[i - 4] == '.'))
  if((scopesettings.csvexport & CSV_EXPORT_DECODER) && (i > 4) && (path[i - 4] == '.'))     //v1.01c4: only when switched on (Settings > Files & USB)
  {
    path[i - 3] = 'c';
    path[i - 2] = 's';
    path[i - 1] = 'v';

    if(f_open(&dec_fp, path, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK)
    {
      //v1.01d1: or the Watch table
      if(dec_watch_view)
      {
        dec_put("Key;Last value;Info;Count;Age\r\n");

        for(e = 0; e < dec_watch_n; e++)
        {
          watch_row_fields(e, f);

          for(i = 0; i < 5; i++)
            dec_put_csv_field(f[i], i == 4);
        }
      }
      else
      {
      dec_put("#;Time;Event;Value;Ack;Info\r\n");

      for(e = 0; e < i2c_nev; e++)
      {
        dec_row_fields(e, f);

        for(i = 0; i < 6; i++)
          dec_put_csv_field(f[i], i == 5);
      }
      }

      f_close(&dec_fp);

      for(i = 0; i2ct_status[i]; i++);

      i2c_str(i2ct_status + i, " + .csv", i2ct_status + 47);
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//The list to pick from: a window at x, y, w wide, rows of 36, a title with Close; the row cur in green. Drag moves the
//rows, a tap on a row takes it; Close or a tap outside: -1. The screen under it is not kept (the caller draws again).
typedef const char *(*DECPICKNAME)(uint32 i, char *buf);

#define DECP_ROW_H   36
#define DECP_TITLE_H 40

static void dec_pick_draw(int32 x, int32 y, int32 w, uint32 rows, const char *title, uint32 n, DECPICKNAME name, int32 cur, int32 top)
{
  //char   buf[48];
  char   buf[64];     //v1.01c3: chip names up to 56 characters
  uint32 r;
  int32  ry, h = DECP_TITLE_H + (int32)(rows * DECP_ROW_H) + 4;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(x, y, w, h);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rect(x, y, w, h);

  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  display_text(x + 10, y + 12, (int8 *)title);
  i2cw_cbutton(x + w - 78, y + 3, 72, "Close", 0x00A03030, WHITE_COLOR);

  for(r = 0; (r < rows) && ((top + (int32)r) < (int32)n); r++)
  {
    ry = y + DECP_TITLE_H + (int32)(r * DECP_ROW_H);
    display_set_fg_color(((top + (int32)r) == cur) ? 0x0040C040 : (((top + r) & 1) ? 0x00303030 : 0x00262626));
    display_fill_rect(x + 2, ry, w - 14, DECP_ROW_H - 2);
    display_set_fg_color(((top + (int32)r) == cur) ? BLACK_COLOR : WHITE_COLOR);
    display_set_font(&font_3);
    display_text(x + 12, ry + 9, (int8 *)name((uint32)(top + (int32)r), buf));
  }

  //Scroll bar
  if(n > rows)
  {
    int32 bh = (int32)((rows * rows * DECP_ROW_H) / n), by;

    if(bh < 12) bh = 12;
    by = y + DECP_TITLE_H + (int32)(((uint32)top * ((rows * DECP_ROW_H) - (uint32)bh)) / (n - rows));
    display_set_fg_color(LIGHTGREY_COLOR);
    display_fill_rect(x + w - 10, by, 6, bh);
  }

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(x, y, w + 1, h + 1);
}

static int32 dec_pick(int32 x, int32 y, int32 w, uint32 rows, const char *title, uint32 n, DECPICKNAME name, int32 cur)
{
  int32 h = DECP_TITLE_H + (int32)(rows * DECP_ROW_H) + 4, maxtop = (n > rows) ? (int32)(n - rows) : 0;
  int32 top = 0, top0, y0, nt, moved, r;

  //The current row in view
  if(cur >= 0)
  {
    top = cur - (int32)(rows / 2);
    if(top > maxtop) top = maxtop;
    if(top < 0)      top = 0;
  }

  tp_i2c_wait_for_touch_release();
  dec_pick_draw(x, y, w, rows, title, n, name, cur, top);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    //Outside or Close
    if(((int32)xtouch < x) || ((int32)xtouch > (x + w)) || ((int32)ytouch < y) || ((int32)ytouch > (y + h)) ||
       (((int32)ytouch < (y + DECP_TITLE_H)) && ((int32)xtouch >= (x + w - 80))))
    {
      tp_i2c_wait_for_touch_release();
      return(-1);
    }

    y0    = ytouch;
    top0  = top;
    moved = 0;

    while(havetouch)
    {
      if((((int32)ytouch - y0) > 8) || ((y0 - (int32)ytouch) > 8))
        moved = 1;

      nt = top0 + ((y0 - (int32)ytouch) / DECP_ROW_H);

      if(nt < 0)      nt = 0;
      if(nt > maxtop) nt = maxtop;

      if(nt != top)
      {
        top = nt;
        dec_pick_draw(x, y, w, rows, title, n, name, cur, top);
      }

      tp_i2c_read_status();
    }

    if(!moved && (y0 >= (y + DECP_TITLE_H)))
    {
      r = top + ((y0 - (y + DECP_TITLE_H)) / DECP_ROW_H);

      if((r >= 0) && (r < (int32)n))
        return(r);
    }
  }
}

//The names for the pick list: the saved files, the baud rates
static const char *dec_file_name(uint32 i, char *buf)
{
  (void)buf;
  return(dec_files[i]);
}

static const char *dec_uart_baud_name(uint32 i, char *buf)
{
  scope_print_decimal(buf, uart_bauds[i % UART_BAUDS], 0, 0);
  return(buf);
}

static const char *dec_lin_baud_name(uint32 i, char *buf)
{
  scope_print_decimal(buf, lin_bauds[i % LIN_BAUDS], 0, 0);
  return(buf);
}

//The *.txt files of \decoder\, sorted by name
#if 0     //v1.01d8: the sub folders of the protocols too (below)
static void dec_read_files(void)
{
  DIR     dir;
  FILINFO fno;
  uint32  len, i, k;

  dec_nfiles = 0;

  if(f_opendir(&dir, DEC_FOLDER) != FR_OK)
    return;

  while((dec_nfiles < DEC_MAX_FILES) && (f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    if(fno.fattrib & AM_DIR)
      continue;

    for(len = 0; fno.fname[len]; len++);

    if((len < 5) || (len >= DEC_FNAME) || !i2cd_streq(&fno.fname[len - 4], ".txt"))
      continue;

    //Insert in name order
    for(k = dec_nfiles; k > 0; k--)
    {
      for(i = 0; dec_files[k - 1][i] && (dec_files[k - 1][i] == fno.fname[i]); i++);

      if((uint8)dec_files[k - 1][i] <= (uint8)fno.fname[i])
        break;

      for(i = 0; i < DEC_FNAME; i++)
        dec_files[k][i] = dec_files[k - 1][i];
    }

    for(i = 0; i <= len; i++)
      dec_files[k][i] = fno.fname[i];

    dec_nfiles++;
  }

  f_closedir(&dir);
}

#endif
//v1.01d8: the .txt files of one folder (sub: its name before the file's, 0 for \decoder itself), in name order
//after the ones read before
static void dec_read_folder(const char *sub)
{
  DIR     dir;
  FILINFO fno;
  uint32  len, i, k, first = dec_nfiles, pl = 0;
  char    path[40], pre[12];

  pre[0] = 0;

  if(sub)
  {
    pl = (uint32)(i2c_str(i2c_str(pre, sub, pre + 10), "\\", pre + 11) - pre);
    i2c_str(i2c_str(path, DEC_FOLDER "\\", path + 39), sub, path + 39);
  }
  else
    i2c_str(path, DEC_FOLDER, path + 39);

  if(f_opendir(&dir, path) != FR_OK)
    return;

  while((dec_nfiles < DEC_MAX_FILES) && (f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    if(fno.fattrib & AM_DIR)
      continue;

    for(len = 0; fno.fname[len]; len++);

    if((len < 5) || ((len + pl) >= DEC_FNAME) || !i2cd_streq(&fno.fname[len - 4], ".txt"))
      continue;

    //Insert in name order (among the files of this folder)
    for(k = dec_nfiles; k > first; k--)
    {
      for(i = 0; dec_files[k - 1][pl + i] && (dec_files[k - 1][pl + i] == fno.fname[i]); i++);

      if((uint8)dec_files[k - 1][pl + i] <= (uint8)fno.fname[i])
        break;

      for(i = 0; i < DEC_FNAME; i++)
        dec_files[k][i] = dec_files[k - 1][i];
    }

    for(i = 0; i < pl; i++)
      dec_files[k][i] = pre[i];

    for(i = 0; i <= len; i++)
      dec_files[k][pl + i] = fno.fname[i];

    dec_nfiles++;
  }

  f_closedir(&dir);
}

static void dec_read_files(void)
{
  uint32 i, pr = scope_dec_proto % DEC_PROTOS;

  dec_nfiles = 0;
  dec_read_folder(dec_sub[pr]);

  for(i = 0; i < DEC_PROTOS; i++)
    if(i != pr)
      dec_read_folder(dec_sub[i]);

  //dec_read_folder(0);     //Dusan: the older files right in \decoder are not read
}

//One line of a saved file on the screen: a table row in the columns of the List (fields split at commas outside
//quotes), any other line as it is
#if 0     //v1.01d9: the Load view with Prev / Next, its columns and the drag left / right (below)
static void dec_view_line(int32 y, const char *s, uint32 len)
{
  //static const int16 colx[6] = { I2CT_X_NUM, I2CT_X_TIME, I2CT_X_EVENT, I2CT_X_VALUE, I2CT_X_ACK, I2CT_X_INFO };
  static const int16 colx[6] = { 8, 56, 120, 192, 360, 452 };     //v1.01d8: the columns of v1.01d6 (the List's move with their texts)
  static const uint32 colc[6] = { WHITE_COLOR, LIGHTGREY_COLOR, 0x0060B0FF, 0x0060B0FF, GREEN_COLOR, WHITE_COLOR };
  char   b[100];
  uint32 i, k = 0, c = 0, q = 0, comma = 0, bad;

  for(i = 0; i < len; i++)
    if(s[i] == ',')
      comma = 1;

  if(!comma)
  {
    for(i = 0; (i < len) && (i < 98); i++)
      b[i] = s[i];

    b[i] = 0;
    display_set_fg_color(YELLOW_COLOR);
    display_text(8, y, (int8 *)b);
    return;
  }

  for(i = 0; i <= len; i++)
  {
    if((i == len) || ((s[i] == ',') && !q))
    {
      b[k] = 0;

      if(c < 6)
      {
        //The errors in red as in the List
        bad = (c == 4) && b[0] && !((b[0] == 'O') && (b[1] == 'K')) && !((b[0] == 'A') && (b[1] == 'C')) &&
              !((b[0] == 'P') && (b[1] == 'r')) && !((b[0] == 'C') && (b[1] == 'R'));
        //display_set_fg_color((y < (I2CT_Y0 - 10)) ? ORANGE_COLOR : bad ? RED_COLOR : colc[c]);
        //v1.01d6: the rows start at y 32 now; the head row of the table ("#,Time,...") in orange
        display_set_fg_color(((s[0] == '#') && ((s[1] == ',') || (s[1] == ';'))) ? ORANGE_COLOR : bad ? RED_COLOR : colc[c]);
        display_text(colx[c], y, (int8 *)b);
      }

      c++;
      k = 0;
      continue;
    }

    if(s[i] == '"')
    {
      //A doubled quote in quotes is one quote
      if(q && ((i + 1) < len) && (s[i + 1] == '"'))
      {
        if(k < 98) b[k++] = '"';
        i++;
      }
      else
        q ^= 1;

      continue;
    }

    if(k < 98)
      b[k++] = s[i];
  }
}

#define DECV_ROWS    21
#define DECV_ROW_H   20
//#define DECV_Y0      48
#define DECV_Y0      32     //v1.01d6: 21 rows from the top of the table frame (29 .. 454)

static uint8 dec_view_del = 0;     //v1.01b6: Delete tapped once, waiting for the second tap

static void dec_view_draw(const char *fname, uint32 top)
{
  uint32 r, l, a, b;
  int32  bh, by;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 0, 800, 480);

  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  i2ct_frame();     //v1.01b5
  display_set_fg_color(ORANGE_COLOR);
  display_text(10, 8, (int8 *)fname);
  i2ct_close_button();

  //v1.01b6: Delete with a second tap as the confirmation
  i2ct_pbutton(I2CT_LAST_Y, "Delete", dec_view_del ? "Sure?" : "file", RED_COLOR, dec_view_del);     //v1.01d7: was 428

  if(dec_view_del)
  {
    display_set_font(&font_3);
    display_set_fg_color(RED_COLOR);
    display_text(330, 8, "Tap Delete again to delete the file");
  }

  display_set_font(&font_0);

  for(r = 0; (r < DECV_ROWS) && ((top + r) < dec_txt_n); r++)
  {
    l = top + r;
    a = dec_txt_line[l];

    //The line without its end
    for(b = a; dec_txt[b] && (dec_txt[b] != '\r') && (dec_txt[b] != '\n'); b++);

    display_set_fg_color((r & 1) ? 0x00202830 : 0x00101418);
    display_fill_rect(4, DECV_Y0 + (int32)(r * DECV_ROW_H), 700, DECV_ROW_H);
    dec_view_line(DECV_Y0 + (int32)(r * DECV_ROW_H) + 2, &dec_txt[a], b - a);
  }

  //Scroll bar
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(708, DECV_Y0, 8, DECV_ROWS * DECV_ROW_H);

  if(dec_txt_n > DECV_ROWS)
  {
    bh = (DECV_ROWS * DECV_ROWS * DECV_ROW_H) / (int32)dec_txt_n;
    if(bh < 12) bh = 12;
    by = DECV_Y0 + (int32)((top * (uint32)((DECV_ROWS * DECV_ROW_H) - bh)) / (dec_txt_n - DECV_ROWS));
    display_set_fg_color(LIGHTGREY_COLOR);
    display_fill_rect(708, by, 8, bh);
  }

  i2ct_frame_end(dec_txt_n, "lines", top, DECV_ROWS, dec_txt_n);     //v1.01d6

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

//Load: pick a file of \decoder\ and show it (dragged with the finger) until Close
static void dec_list_load(void)
{
  char   path[64], *p;
  UINT   br = 0;
  int32  f, top = 0, maxtop, top0, y0, nt;
  uint32 i;

  dec_read_files();

  if(!dec_nfiles)
  {
    i2c_str(i2ct_status, "No files in \\protocol_log", i2ct_status + 47);     //v1.01e1
    return;
  }

  f = dec_pick(200, 40, 400, 11, "Load a saved List", dec_nfiles, dec_file_name, -1);

  if(f < 0)
    return;

  p = i2c_str(path, DEC_FOLDER "\\", path + 63);
  i2c_str(p, dec_files[f], path + 63);

  if(f_open(&dec_fp, path, FA_READ) != FR_OK)
  {
    i2c_str(i2ct_status, "Load failed", i2ct_status + 47);
    return;
  }

  if(f_read(&dec_fp, dec_txt, DEC_TXT_SIZE - 1, &br) != FR_OK)
    br = 0;

  f_close(&dec_fp);
  dec_txt[br] = 0;

  //The starts of the lines
  dec_txt_n = 0;

  for(i = 0; (i < br) && (dec_txt_n < DEC_TXT_LINES); )
  {
    dec_txt_line[dec_txt_n++] = i;

    while((i < br) && (dec_txt[i] != '\n'))
      i++;

    i++;
  }

  maxtop = (dec_txt_n > DECV_ROWS) ? (int32)(dec_txt_n - DECV_ROWS) : 0;
  dec_view_del = 0;
  dec_view_draw(dec_files[f], 0);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    if((xtouch >= 718) && (ytouch <= 44))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    //v1.01b6: Delete: the first tap asks, the second deletes; any other touch cancels
    if((xtouch >= 718) && (ytouch >= 424))
    {
      tp_i2c_wait_for_touch_release();

      if(!dec_view_del)
      {
        dec_view_del = 1;
        dec_view_draw(dec_files[f], (uint32)top);
        continue;
      }

      dec_view_del = 0;
      p = i2c_str(i2ct_status, (f_unlink(path) == FR_OK) ? "Deleted " : "Delete failed ", i2ct_status + 47);
      i2c_str(p, dec_files[f], i2ct_status + 47);
      break;
    }

    if(dec_view_del)
    {
      dec_view_del = 0;
      tp_i2c_wait_for_touch_release();
      dec_view_draw(dec_files[f], (uint32)top);
      continue;
    }

    y0   = ytouch;
    top0 = top;

    while(havetouch)
    {
      nt = top0 + ((y0 - (int32)ytouch) / DECV_ROW_H);

      if(nt < 0)      nt = 0;
      if(nt > maxtop) nt = maxtop;

      if(nt != top)
      {
        top = nt;
        dec_view_draw(dec_files[f], (uint32)top);
      }

      tp_i2c_read_status();
    }
  }
}

#endif
//v1.01d9: the Load view as the List: the columns as wide as the longest field of each (the table rows of the file),
//the whole moved left by decv_hoff (dragged left / right); Prev / Next: the file before / after it in the same folder
static int32 decv_cx[6] = { 8, 56, 120, 192, 360, 452 };
static int32 decv_hoff = 0, decv_hmax = 0;

//The fields of a line split at the commas outside quotes (a doubled quote in quotes is one quote): the field c into
//b (100); the number of fields
static uint32 decv_field(const char *s, uint32 len, uint32 want, char *b)
{
  uint32 i, k = 0, c = 0, q = 0;

  b[0] = 0;

  for(i = 0; i <= len; i++)
  {
    if((i == len) || ((s[i] == ',') && !q))
    {
      if(c == want)
        b[k] = 0;

      c++;
      k = 0;
      continue;
    }

    if(s[i] == '"')
    {
      if(q && ((i + 1) < len) && (s[i + 1] == '"'))
      {
        if((c == want) && (k < 98)) b[k++] = '"';
        i++;
      }
      else
        q ^= 1;

      continue;
    }

    if((c == want) && (k < 98))
      b[k++] = s[i];
  }

  return(c);
}

static uint32 decv_linelen(uint32 l)
{
  uint32 a = dec_txt_line[l], b;

  for(b = a; dec_txt[b] && (dec_txt[b] != '\r') && (dec_txt[b] != '\n'); b++);

  return(b - a);
}

static void decv_columns(void)
{
  char   b[100];
  uint32 l, len, n, c, k, mx[6] = { 1, 4, 5, 5, 6, 4 }, wide = 0, comma;
  const char *s;

  for(l = 0; l < dec_txt_n; l++)
  {
    s   = &dec_txt[dec_txt_line[l]];
    len = decv_linelen(l);

    for(k = 0, comma = 0; k < len; k++)
      if(s[k] == ',')
        comma = 1;

    if(!comma)
    {
      if(len > wide) wide = len;
      continue;
    }

    n = decv_field(s, len, 99, b);

    for(c = 0; (c < n) && (c < 6); c++)
    {
      decv_field(s, len, c, b);

      for(k = 0; b[k]; k++);

      if(k > mx[c])
        mx[c] = k;
    }
  }

  for(c = 0; c < 5; c++)
    if(mx[c] > 40)
      mx[c] = 40;

  decv_cx[0] = 8;

  for(c = 1; c < 6; c++)
    decv_cx[c] = decv_cx[c - 1] + (int32)(mx[c - 1] * 8) + 16;

  decv_hmax = decv_cx[5] + (int32)(mx[5] * 8) + 8;

  if(decv_hmax < (int32)((wide * 8) + 16))
    decv_hmax = (int32)((wide * 8) + 16);

  decv_hmax -= 704;

  if(decv_hmax < 0)
    decv_hmax = 0;

  if(decv_hoff > decv_hmax)
    decv_hoff = decv_hmax;
}

static void dec_view_line(int32 y, const char *s, uint32 len)
{
  static const uint32 colc[6] = { WHITE_COLOR, LIGHTGREY_COLOR, 0x0060B0FF, 0x0060B0FF, GREEN_COLOR, WHITE_COLOR };
  char   b[100];
  uint32 i, c, n, comma = 0, bad;

  for(i = 0; i < len; i++)
    if(s[i] == ',')
      comma = 1;

  if(!comma)
  {
    for(i = 0; (i < len) && (i < 98); i++)
      b[i] = s[i];

    b[i] = 0;
    display_set_fg_color(YELLOW_COLOR);
    i2ct_txt(8 - decv_hoff, y, b);
    return;
  }

  n = decv_field(s, len, 99, b);

  for(c = 0; (c < n) && (c < 6); c++)
  {
    decv_field(s, len, c, b);

    //The errors in red as in the List
    bad = (c == 4) && b[0] && !((b[0] == 'O') && (b[1] == 'K')) && !((b[0] == 'A') && (b[1] == 'C')) &&
          !((b[0] == 'P') && (b[1] == 'r')) && !((b[0] == 'C') && (b[1] == 'R')) && !((b[0] == 'R') && (b[1] == 'e'));
    display_set_fg_color(((s[0] == '#') && ((s[1] == ',') || (s[1] == ';'))) ? ORANGE_COLOR : bad ? RED_COLOR : colc[c]);
    i2ct_txt(decv_cx[c] - decv_hoff, y, b);
  }
}

#define DECV_ROWS    21
#define DECV_ROW_H   20
#define DECV_Y0      32     //v1.01d6: 21 rows from the top of the table frame (29 .. 454)

static uint8 dec_view_del = 0;     //v1.01b6: Delete tapped once, waiting for the second tap

//The file before (dir -1) / after (+1) f in its folder, -1 none
static int32 dec_view_near(int32 f, int32 dir)
{
  int32  g = f + dir;
  uint32 k;

  if((g < 0) || ((uint32)g >= dec_nfiles))
    return(-1);

  //The same folder: the same name up to the backslash
  for(k = 0; dec_files[f][k] && (dec_files[f][k] != '\\'); k++)
    if(dec_files[g][k] != dec_files[f][k])
      return(-1);

  return((dec_files[g][k] == '\\') ? g : -1);
}

static void dec_view_draw(int32 f, uint32 top)
{
  uint32 r, l;
  int32  bh, by;
  const char *fname = dec_files[f];

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 0, 800, 480);

  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  i2ct_frame();
  display_set_fg_color(ORANGE_COLOR);
  display_text(10, 8, (int8 *)fname);
  i2ct_close_button();

  //Prev / Next file of the folder (grey when there is none), Delete with a second tap as the confirmation
  i2ct_pbutton(54, "Prev", "file", (dec_view_near(f, -1) >= 0) ? 0x0060D060 : LIGHTGREY1_COLOR, 0);
  i2ct_pbutton(I2CT_Y_DATA, "Next", "file", (dec_view_near(f, 1) >= 0) ? 0x0060D060 : LIGHTGREY1_COLOR, 0);
  i2ct_pbutton(I2CT_LAST_Y, "Delete", dec_view_del ? "Sure?" : "file", RED_COLOR, dec_view_del);

  if(dec_view_del)
  {
    display_set_font(&font_3);
    display_set_fg_color(RED_COLOR);
    display_text(330, 8, "Tap Delete again to delete the file");
  }

  display_set_font(&font_0);

  for(r = 0; (r < DECV_ROWS) && ((top + r) < dec_txt_n); r++)
  {
    l = top + r;

    display_set_fg_color((r & 1) ? 0x00202830 : 0x00101418);
    display_fill_rect(4, DECV_Y0 + (int32)(r * DECV_ROW_H), 700, DECV_ROW_H);
    dec_view_line(DECV_Y0 + (int32)(r * DECV_ROW_H) + 2, &dec_txt[dec_txt_line[l]], decv_linelen(l));
  }

  //Scroll bar
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(708, DECV_Y0, 8, DECV_ROWS * DECV_ROW_H);

  if(dec_txt_n > DECV_ROWS)
  {
    bh = (DECV_ROWS * DECV_ROWS * DECV_ROW_H) / (int32)dec_txt_n;
    if(bh < 12) bh = 12;
    by = DECV_Y0 + (int32)((top * (uint32)((DECV_ROWS * DECV_ROW_H) - bh)) / (dec_txt_n - DECV_ROWS));
    display_set_fg_color(LIGHTGREY_COLOR);
    display_fill_rect(708, by, 8, bh);
  }

  {
    int32 keep = i2ct_hmax;     //the hint of the bottom band by the width of this file

    i2ct_hmax = decv_hmax;
    i2ct_frame_end(dec_txt_n, "lines", top, DECV_ROWS, dec_txt_n);
    i2ct_hmax = keep;
  }

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

//The file f read into dec_txt (its lines, its columns): 0 when it cannot be read; path gets its path
static uint32 dec_view_open(int32 f, char *path)
{
  UINT   br = 0;
  uint32 i;

  i2c_str(i2c_str(path, DEC_FOLDER "\\", path + 63), dec_files[f], path + 63);

  if(f_open(&dec_fp, path, FA_READ) != FR_OK)
    return(0);

  if(f_read(&dec_fp, dec_txt, DEC_TXT_SIZE - 1, &br) != FR_OK)
    br = 0;

  f_close(&dec_fp);
  dec_txt[br] = 0;

  dec_txt_n = 0;

  for(i = 0; (i < br) && (dec_txt_n < DEC_TXT_LINES); )
  {
    dec_txt_line[dec_txt_n++] = i;

    while((i < br) && (dec_txt[i] != '\n'))
      i++;

    i++;
  }

  decv_hoff = 0;
  decv_columns();
  return(1);
}

//Load: pick a file of the folders of \decoder and show it (dragged with the finger) until Close
static void dec_list_load(void)
{
  char   path[64], *p;
  int32  f, g, top = 0, maxtop, top0, y0, x0, h0, nt, horiz;

  dec_read_files();

  if(!dec_nfiles)
  {
    i2c_str(i2ct_status, "No files in \\protocol_log", i2ct_status + 47);     //v1.01e1
    return;
  }

  f = dec_pick(200, 40, 400, 11, "Load a saved List", dec_nfiles, dec_file_name, -1);

  if(f < 0)
    return;

  //v1.01e6: the box while the file is read; an error in it, else it goes and the file is shown
  scope_busy_buffer(displaybuffer4);
  scope_busy_open("Load List", "Loading...", 0x0060D060);

  if(!dec_view_open(f, path))
  {
    i2c_str(i2ct_status, "Load failed", i2ct_status + 47);
    scope_busy_done_wait("Load failed", RED_COLOR, scopesettings.confirmationmode);     //v1.01e7
    return;
  }

  scope_busy_close();

  maxtop = (dec_txt_n > DECV_ROWS) ? (int32)(dec_txt_n - DECV_ROWS) : 0;
  dec_view_del = 0;
  dec_view_draw(f, 0);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    if((xtouch >= 718) && (ytouch <= 44))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    //Prev / Next: the file before / after it in its folder
    if((xtouch >= 718) && (ytouch >= 52) && (ytouch < 150) && !dec_view_del)
    {
      g = dec_view_near(f, (ytouch < 101) ? -1 : 1);
      tp_i2c_wait_for_touch_release();

      if((g >= 0) && dec_view_open(g, path))
      {
        f      = g;
        top    = 0;
        maxtop = (dec_txt_n > DECV_ROWS) ? (int32)(dec_txt_n - DECV_ROWS) : 0;
      }

      dec_view_draw(f, (uint32)top);
      continue;
    }

    //v1.01b6: Delete: the first tap asks, the second deletes; any other touch cancels
    if((xtouch >= 718) && (ytouch >= 424))
    {
      tp_i2c_wait_for_touch_release();

      if(!dec_view_del)
      {
        dec_view_del = 1;
        dec_view_draw(f, (uint32)top);
        continue;
      }

      dec_view_del = 0;
      p = i2c_str(i2ct_status, (f_unlink(path) == FR_OK) ? "Deleted " : "Delete failed ", i2ct_status + 47);
      i2c_str(p, dec_files[f], i2ct_status + 47);
      break;
    }

    if(dec_view_del)
    {
      dec_view_del = 0;
      tp_i2c_wait_for_touch_release();
      dec_view_draw(f, (uint32)top);
      continue;
    }

    //Drag: up / down the lines, left / right the columns (by the first move)
    y0    = ytouch;
    x0    = xtouch;
    top0  = top;
    h0    = decv_hoff;
    horiz = -1;

    while(havetouch)
    {
      int32 dx = (int32)xtouch - x0, dy = (int32)ytouch - y0;

      if((horiz < 0) && ((dx > 8) || (dx < -8) || (dy > 8) || (dy < -8)))
        horiz = (((dx < 0) ? -dx : dx) > ((dy < 0) ? -dy : dy)) ? 1 : 0;

      if(horiz == 1)
      {
        nt = h0 - dx;

        if(nt < 0)         nt = 0;
        if(nt > decv_hmax) nt = decv_hmax;

        if(nt != decv_hoff)
        {
          decv_hoff = nt;
          dec_view_draw(f, (uint32)top);
        }
      }
      else if(horiz == 0)
      {
        nt = top0 + ((y0 - (int32)ytouch) / DECV_ROW_H);

        if(nt < 0)      nt = 0;
        if(nt > maxtop) nt = maxtop;

        if(nt != top)
        {
          top = nt;
          dec_view_draw(f, (uint32)top);
        }
      }

      tp_i2c_read_status();
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01b6: the List's rows: decoded, numbered and annotated (chips loaded from the SD card when load), then the filter
//(All, NACK / errors only, UART TX / RX only, one I2C address: its whole transactions) keeps only its rows
#define DEC_FILT_MAX    20
static uint8  dec_filt_code[DEC_FILT_MAX];
static uint8  dec_filt_addr[DEC_FILT_MAX];
static uint32 dec_filt_id[DEC_FILT_MAX];     //v1.01c8: CAN IDs
static char   dec_filt_name[DEC_FILT_MAX][24];
static uint32 dec_filt_n;
uint8         dec_list_jumped = 0;     //the List moved the trace (the decoder window closes then)

//v1.01e0: the UART bytes of each line joined into lines that end with CR or LF (an LF right after the CR goes with
//it), 60 characters at most a line; the text as ASCII (not printable: '.') or HEX bytes, in i2ct_info
static void uart_join(void)
{
  int32  open[2] = { -1, -1 }, last[2] = { -1, -1 };
  uint8  cr[2] = { 0, 0 };
  uint32 e, k = 0, l, c, len;
  char  *p;
  I2CEVENT ev, *m;

  for(e = 0; e < i2c_nev; e++)
  {
    ev = i2c_ev[e];

    if(ev.type != DEC_EV_UART)
    {
      i2c_ev[k++] = ev;
      continue;
    }

    l = ev.line & 1;
    c = ev.v16 & 0xFF;

    //The LF after a CR: with the line before it
    if((c == '\n') && cr[l] && (open[l] < 0) && (last[l] >= 0))
    {
      m = &i2c_ev[last[l]];
      m->i1 = ev.i1;
      m->v16++;
      m->flags |= ev.flags;

      if(scope_uart_view == 2)
      {
        for(p = i2ct_info[last[l]], len = 0; p[len]; len++);
        if(len < (I2C_INFO_LEN - 4)) i2c_str(&p[len], "0A ", &p[I2C_INFO_LEN - 1]);
      }

      cr[l] = 0;
      continue;
    }

    if(open[l] < 0)
    {
      i2c_ev[k]      = ev;
      i2c_ev[k].type = DEC_EV_UARTMSG;
      i2c_ev[k].v16  = 0;
      i2c_ev[k].flags = 0;
      i2ct_info[k][0] = 0;
      open[l] = (int32)k;
      k++;
    }

    m = &i2c_ev[open[l]];
    m->i1 = ev.i1;
    m->v16++;
    m->flags |= ev.flags;

    p = i2ct_info[open[l]];

    for(len = 0; p[len]; len++);

    if(scope_uart_view == 2)
    {
      if(len < (I2C_INFO_LEN - 4))
      {
        p[len]     = "0123456789ABCDEF"[c >> 4];
        p[len + 1] = "0123456789ABCDEF"[c & 15];
        p[len + 2] = ' ';
        p[len + 3] = 0;
        len += 3;
      }
    }
    else if((c != '\r') && (c != '\n') && (len < (I2C_INFO_LEN - 2)))
    {
      p[len]     = ((c >= 32) && (c < 127)) ? (char)c : '.';
      p[len + 1] = 0;
      len++;
    }

    cr[l] = (c == '\r');

    //The end of the line
    if((c == '\r') || (c == '\n') || (len >= ((scope_uart_view == 2) ? 60u : 60u)))
    {
      last[l] = open[l];
      open[l] = -1;
    }
  }

  i2c_nev = k;
}

static void i2ct_prepare(uint32 load)
{
  uint32 e, n;

  //v1.01d8: the IR files read again when the List opens (before the decoding that uses them)
  if(load && (scope_dec_proto == DEC_IR))
    ir_files_load();

  dec_decode();

  for(e = 0, n = 0; e < i2c_nev; e++)
  {
    //if((i2c_ev[e].type == I2C_EV_START) || (i2c_ev[e].type == DEC_EV_SPIFRAME) || (i2c_ev[e].type == DEC_EV_UART) ||
    //   (i2c_ev[e].type == DEC_EV_OWRESET) || (i2c_ev[e].type == DEC_EV_LINBREAK))
    if(dec_ev_trn_start(i2c_ev[e].type))     //v1.01c8: + CAN SOF
      n++;

    i2ct_trn[e] = (uint16)n;
  }

  if(load)
    scope_i2c_load_chips();

  //v1.01c2: the chips of 1-Wire / SPI
  //(and when the chips of the other protocol are loaded)
  //if((load || (xc_loaded != ((scope_dec_proto == DEC_1WIRE) ? XC_OW : XC_SPI))) && ((scope_dec_proto == DEC_1WIRE) || (scope_dec_proto == DEC_SPI)))
  //  xc_load((scope_dec_proto == DEC_1WIRE) ? XC_OW : XC_SPI);
  //v1.01c8: + the chips of CAN
  if((dec_xc_kind() < XC_KINDS) && (load || (xc_loaded != (int32)dec_xc_kind())))
    xc_load(dec_xc_kind());

  i2ct_annotate();
  ow_annotate();
  spi_annotate();     //v1.01c2
  can_annotate();     //v1.01c8
  dmx_annotate();     //v1.01c9
  ws_annotate();      //v1.01d2
  lin_annotate();     //v1.01d2

  //v1.01e0: UART lines (not in the Watch view: it joins the characters itself)
  if((scope_dec_proto == DEC_UART) && scope_uart_view && !dec_watch_view)
  {
    uart_join();

    for(e = 0, n = 0; e < i2c_nev; e++)
    {
      if(dec_ev_trn_start(i2c_ev[e].type))
        n++;

      i2ct_trn[e] = (uint16)n;
    }
  }

  //v1.01b9: the normal NACKs marked while all rows are there (the filter may take the STOP away)
  if(scope_dec_proto == DEC_I2C)
  {
    for(e = 0; e < i2c_nev; e++)
      if(i2c_ev[e].type == I2C_EV_BYTE)
        i2c_ev[e].flags = (uint8)(0x40 | (dec_i2c_nack_normal(e) ? 0x80 : 0));
  }

  //v1.01b8: the statistics of the whole record (before the filter)
  for(e = 0, dec_stat_err = 0, dec_stat_real = 0; e < i2c_nev; e++)
    if(dec_ev_error(e))
    {
      dec_stat_err++;

      if(!dec_i2c_nack_normal(e))
        dec_stat_real++;
    }

  //dec_stat_baud = ((scope_dec_proto == DEC_UART) || (scope_dec_proto == DEC_LIN)) ? dec_measure_baud() : 0;
  dec_stat_baud = ((scope_dec_proto == DEC_UART) || (scope_dec_proto == DEC_LIN) || (scope_dec_proto == DEC_CAN)) ? dec_measure_baud() : 0;     //v1.01c8
}

//The 7 bit address of the I2C transaction the event e is in, 0x100 none
static uint32 i2ct_trn_addr(uint32 e)
{
  uint32 k = e;

  //Back to its START / Sr
  while((k > 0) && (i2c_ev[k].type != I2C_EV_START) && (i2c_ev[k].type != I2C_EV_RESTART))
    k--;

  for(; k < i2c_nev; k++)
  {
    if((i2c_ev[k].type == I2C_EV_BYTE) && (i2c_ev[k].addr == 1))
      return((uint32)(i2c_ev[k].value >> 1));

    if((k > e) && (i2c_ev[k].type != I2C_EV_BYTE))
      break;
  }

  return(0x100);
}

//v1.01c8: the ID of the CAN frame a row belongs to (bit 31 extended), 0xFFFFFFFF none (no ID decoded)
static uint32 can_row_id(uint32 e)
{
  int32  k = (int32)e;
  uint32 j;

  //Back to the SOF of the frame
  while((k > 0) && (i2c_ev[k].type != DEC_EV_CANSOF))
    k--;

  for(j = (uint32)k; j < i2c_nev; j++)
  {
    if((j > (uint32)k) && (i2c_ev[j].type == DEC_EV_CANSOF))
      break;

    if((i2c_ev[j].type == DEC_EV_CANFIELD) && (i2c_ev[j].addr == CAN_F_ID))
      return(can_ev_id(&i2c_ev[j]) | ((i2c_ev[j].flags & CAN_FL_EXT) ? 0x80000000 : 0));
  }

  return(0xFFFFFFFF);
}

//v1.01e0: the key of the frame (transaction) of the row e for the filter, 0xFFFFFFFF none: LIN the ID, IR the
//protocol << 16 | the address, SPI the first word of the frame, 1-Wire the first byte after the RESET (ROM command)
static uint32 dec_trn_key(uint32 e)
{
  uint32 s = e, k;
  const I2CEVENT *ev;

  while((s > 0) && (i2ct_trn[s - 1] == i2ct_trn[e]))
    s--;

  for(k = s; (k < i2c_nev) && (i2ct_trn[k] == i2ct_trn[e]); k++)
  {
    ev = &i2c_ev[k];

    switch(scope_dec_proto)
    {
      case DEC_LIN:
        if((ev->type == DEC_EV_LINBYTE) && (ev->addr == 1)) return(ev->value & 0x3F);
        break;

      case DEC_IR:
        if(ev->type == DEC_EV_IRFRAME)
          return((ev->flags & (IR_FL_UNKNOWN | IR_FL_NOPREV)) ? 0xFFFFFFFF : (((uint32)ev->line << 16) | ev->v16));
        break;

      case DEC_SPI:
        if(ev->type == DEC_EV_SPIWORD) return(ev->v16);
        break;

      case DEC_1WIRE:
        if(ev->type == DEC_EV_OWBYTE) return(ev->value);
        break;
    }
  }

  return(0xFFFFFFFF);
}

//The name of a key of the filter
static char *dec_key_text(char *p, uint32 key, char *end)
{
  switch(scope_dec_proto)
  {
    case DEC_LIN:   return(i2ct_num(i2c_str(p, "ID ", end), key, 6, scope_i2c_fmt_addr));
    case DEC_IR:    return(i2ct_num(i2c_str(i2c_str(p, ir_pname(key >> 16), end), " ", end), key & 0xFFFF, ((key & 0xFFFF) > 0xFF) ? 16 : 8, (scope_i2c_fmt_addr == 2) ? 0 : scope_i2c_fmt_addr));
    case DEC_SPI:   return(i2ct_num(i2c_str(p, "Cmd ", end), key, scope_spi_16 ? 16 : 8, scope_i2c_fmt_data));
    case DEC_1WIRE: return(i2ct_num(i2c_str(p, "ROM ", end), key, 8, 0));
  }

  *p = 0;
  return(p);
}

static uint32 i2ct_keep(uint32 e)
{
  switch(i2ct_filter)
  {
    case DEC_FILT_ERR:  return(dec_ev_error(e));
    //case DEC_FILT_TX:   return((i2c_ev[e].type == DEC_EV_UART) && !i2c_ev[e].line);
    //case DEC_FILT_RX:   return((i2c_ev[e].type == DEC_EV_UART) && i2c_ev[e].line);
    //v1.01e0: + the UART lines
    case DEC_FILT_TX:   return(((i2c_ev[e].type == DEC_EV_UART) || (i2c_ev[e].type == DEC_EV_UARTMSG)) && !i2c_ev[e].line);
    case DEC_FILT_RX:   return(((i2c_ev[e].type == DEC_EV_UART) || (i2c_ev[e].type == DEC_EV_UARTMSG)) && i2c_ev[e].line);
    case DEC_FILT_KEY:  return(dec_trn_key(e) == i2ct_filter_id);     //v1.01e0
    case DEC_FILT_ADDR: return((i2c_ev[e].type <= I2C_EV_BYTE) && (i2ct_trn_addr(e) == i2ct_filter_addr));
    case DEC_FILT_CANID: return(can_row_id(e) == i2ct_filter_id);     //v1.01c8
    case DEC_FILT_DMXCH: return((i2c_ev[e].type == DEC_EV_DMXBREAK) || ((i2c_ev[e].type == DEC_EV_DMXSLOT) && (i2c_ev[e].v16 == i2ct_filter_id)));     //v1.01c9
  }

  return(1);
}

static void i2ct_filter_apply(void)
{
  static uint8 keep[I2C_MAX_EV];
  uint32 e, k, i;

  if(i2ct_filter == DEC_FILT_ALL)
    return;

  //Decided on the whole record first (the transaction address looks at other rows)
  for(e = 0; e < i2c_nev; e++)
    keep[e] = (uint8)(i2ct_keep(e) ? 1 : 0);

  for(e = 0, k = 0; e < i2c_nev; e++)
  {
    if(!keep[e])
      continue;

    if(k != e)
    {
      i2c_ev[k]   = i2c_ev[e];
      i2ct_trn[k] = i2ct_trn[e];
      irx[k]      = irx[e];     //v1.01d8: the remote / key / carrier of an IR row

      for(i = 0; i < I2C_INFO_LEN; i++)
        i2ct_info[k][i] = i2ct_info[e][i];
    }

    k++;
  }

  i2c_nev = k;
}

//The short name of the filter for its button
static const char *i2ct_filter_name(char *t)
{
  switch(i2ct_filter)
  {
    case DEC_FILT_ERR:  return((scope_dec_proto == DEC_I2C) ? "NACK" : "Errors");
    case DEC_FILT_TX:   return("TX");
    case DEC_FILT_RX:   return("RX");
    case DEC_FILT_ADDR: i2ct_num(t, i2ct_filter_addr, 7, scope_i2c_fmt_addr); return(t);
    case DEC_FILT_CANID: can_id_text(t, i2ct_filter_id & 0x1FFFFFFF, i2ct_filter_id >> 31, (scope_i2c_fmt_addr == 2) ? 0 : scope_i2c_fmt_addr); return(t);     //v1.01c8
    case DEC_FILT_DMXCH: scope_print_decimal(i2c_str(t, "Ch ", t + 7), (int32)i2ct_filter_id, 0, 0); return(t);     //v1.01c9
    case DEC_FILT_KEY:   dec_key_text(t, i2ct_filter_id, t + 9); return(t);     //v1.01e0 (the button shows 9 characters)
  }

  return("All");
}

static const char *dec_filt_list_name(uint32 i, char *buf)
{
  (void)buf;
  return(dec_filt_name[i]);
}

static void dec_filt_add(uint32 code, uint32 addr, const char *name)
{
  char *p;

  if(dec_filt_n >= DEC_FILT_MAX)
    return;

  dec_filt_code[dec_filt_n] = (uint8)code;
  dec_filt_addr[dec_filt_n] = (uint8)addr;
  dec_filt_id[dec_filt_n]   = addr;     //v1.01c8: the whole CAN ID
  p = i2c_str(dec_filt_name[dec_filt_n], name, dec_filt_name[dec_filt_n] + 23);

  if(code == DEC_FILT_ADDR)
    i2ct_num(p, addr, 7, scope_i2c_fmt_addr);

  //v1.01c8: CAN ID (HEX in BIN mode: 29 bits do not fit)
  if(code == DEC_FILT_CANID)
  {
    p = can_id_text(p, addr & 0x1FFFFFFF, addr >> 31, (scope_i2c_fmt_addr == 2) ? 0 : scope_i2c_fmt_addr);

    if(addr >> 31)
      i2c_str(p, " X", dec_filt_name[dec_filt_n] + 23);
  }

  dec_filt_n++;
}

//The filter chosen from a list (the addresses of the whole record); the rows made again. 1 when it changed
//v1.01c9: the DMX channels 1 .. 512 for the list of the filter
static const char *dmx_ch_name(uint32 i, char *buf)
{
  scope_print_decimal(i2c_str(buf, "Channel ", buf + 23), (int32)(i + 1), 0, 0);
  return(buf);
}

static uint32 i2ct_filter_pick(void)
{
  uint32 e, k, a, cur = 0, seen;
  int32  r;

  i2ct_prepare(0);

  dec_filt_n = 0;
  dec_filt_add(DEC_FILT_ALL, 0, "All rows");
  dec_filt_add(DEC_FILT_ERR, 0, (scope_dec_proto == DEC_I2C) ? "NACK only" : "Errors only");

  if(scope_dec_proto == DEC_UART)
  {
    dec_filt_add(DEC_FILT_TX, 0, "TX only");
    dec_filt_add(DEC_FILT_RX, 0, "RX only");
  }

  if(scope_dec_proto == DEC_I2C)
  {
    for(e = 0; e < i2c_nev; e++)
    {
      if((i2c_ev[e].type != I2C_EV_BYTE) || (i2c_ev[e].addr != 1))
        continue;

      a = i2c_ev[e].value >> 1;

      for(k = 0, seen = 0; k < dec_filt_n; k++)
        if((dec_filt_code[k] == DEC_FILT_ADDR) && (dec_filt_addr[k] == a))
          seen = 1;

      if(!seen)
        dec_filt_add(DEC_FILT_ADDR, a, "Address ");
    }
  }

  //v1.01c8: CAN: each ID of the record (as far as the list holds them)
  if(scope_dec_proto == DEC_CAN)
  {
    for(e = 0; e < i2c_nev; e++)
    {
      uint32 id;

      if((i2c_ev[e].type != DEC_EV_CANFIELD) || (i2c_ev[e].addr != CAN_F_ID))
        continue;

      id = can_ev_id(&i2c_ev[e]) | ((i2c_ev[e].flags & CAN_FL_EXT) ? 0x80000000 : 0);

      for(k = 0, seen = 0; k < dec_filt_n; k++)
        if((dec_filt_code[k] == DEC_FILT_CANID) && (dec_filt_id[k] == id))
          seen = 1;

      if(!seen)
        dec_filt_add(DEC_FILT_CANID, id, "ID ");
    }
  }

  //v1.01e0: LIN IDs, IR protocols and addresses, SPI first words, 1-Wire ROM commands of the record
  if((scope_dec_proto == DEC_LIN) || (scope_dec_proto == DEC_IR) || (scope_dec_proto == DEC_SPI) || (scope_dec_proto == DEC_1WIRE))
  {
    for(e = 0; e < i2c_nev; e++)
    {
      uint32 key;
      char   nm[24];

      if(!dec_ev_trn_start(i2c_ev[e].type))
        continue;

      if((key = dec_trn_key(e)) == 0xFFFFFFFF)
        continue;

      for(k = 0, seen = 0; k < dec_filt_n; k++)
        if((dec_filt_code[k] == DEC_FILT_KEY) && (dec_filt_id[k] == key))
          seen = 1;

      if(!seen)
      {
        dec_key_text(nm, key, nm + 23);
        dec_filt_add(DEC_FILT_KEY, key, nm);
      }
    }
  }

  for(k = 0; k < dec_filt_n; k++)
    //if((dec_filt_code[k] == i2ct_filter) && ((i2ct_filter != DEC_FILT_ADDR) || (dec_filt_addr[k] == i2ct_filter_addr)))
    if((dec_filt_code[k] == i2ct_filter) && ((i2ct_filter != DEC_FILT_ADDR) || (dec_filt_addr[k] == i2ct_filter_addr)) &&
       ((i2ct_filter != DEC_FILT_CANID) || (dec_filt_id[k] == i2ct_filter_id)) &&     //v1.01c8
       ((i2ct_filter != DEC_FILT_KEY) || (dec_filt_id[k] == i2ct_filter_id)))     //v1.01e0
      cur = k;

  //v1.01c9: DMX: one channel, chosen from the list of 1 .. 512 after this one
  if(scope_dec_proto == DEC_DMX)
  {
    dec_filt_add(DEC_FILT_DMXCH, 0, "One channel ...");

    if(i2ct_filter == DEC_FILT_DMXCH)
      cur = dec_filt_n - 1;
  }

  r = dec_pick(200, 40, 400, 9, "Show in the List", dec_filt_n, dec_filt_list_name, (int32)cur);

  //v1.01c9: the channel of the DMX filter (Close: the filter as it was)
  if((r >= 0) && (dec_filt_code[r] == DEC_FILT_DMXCH))
  {
    int32 ch = dec_pick(200, 40, 400, 9, "DMX channel", 512, dmx_ch_name, (i2ct_filter == DEC_FILT_DMXCH) ? ((int32)i2ct_filter_id - 1) : 0);

    if(ch < 0)
      r = -1;
    else
      dec_filt_id[r] = (uint32)(ch + 1);
  }

  if(r >= 0)
  {
    i2ct_filter      = dec_filt_code[r];
    i2ct_filter_addr = dec_filt_addr[r];
    i2ct_filter_id   = dec_filt_id[r];     //v1.01c8
    i2ct_filter_kproto = scope_dec_proto;  //v1.01e0
  }

  i2ct_filter_apply();
  return(r >= 0);
}

//A row tapped: the trace moved so its time is in the middle of the screen (not in the long time base / roll)
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d9: a keyboard over the whole screen for a name: text holds the name (max characters), the title above it.
//Keys: digits, letters (Shift: small letters), - + . / _ space, Del (the last character), Cancel, Save. 1 when saved
#define KB_KEY_W    76
#define KB_KEY_H    58
#define KB_X0       22
#define KB_Y0       116

static const char *const kb_rows[4] = { "1234567890", "QWERTYUIOP", "ASDFGHJKL-", "ZXCVBNM+./" };

#if 0     //v1.01e0: kb_key2
static void kb_key(int32 x, int32 y, int32 w, const char *t, uint32 fill, uint32 tc)
{
  display_set_fg_color(fill);
  display_fill_rounded_rect(x, y, w, KB_KEY_H - 6, 4);
  display_set_fg_color(tc);
  display_set_font(&font_3);
  display_text(x + ((w - (int32)scope_text_width(t)) / 2), y + 17, (int8 *)t);
}
#endif

#if 0     //v1.01e0: the case switch, Shift for one letter / kept, the bigger keys (below)
static void kb_draw(const char *title, const char *text, uint32 shift)
{
  char   t[4];
  uint32 r, c;
  int32  tw;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(0, 0, 800, 480);
  display_set_fg_color(0x00505860);
  display_draw_rect(0, 0, 800, 480);

  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  display_text(16, 14, (int8 *)title);

  //The name in its field with a cursor
  display_set_fg_color(0x00182028);
  display_fill_rounded_rect(16, 44, 768, 50, 4);
  display_set_fg_color(0x00505860);
  display_draw_rounded_rect(16, 44, 768, 50, 4);
  display_set_font(&font_5);
  display_set_fg_color(WHITE_COLOR);
  display_text(30, 57, (int8 *)text);
  tw = (int32)scope_text_width(text);
  display_set_fg_color(YELLOW_COLOR);
  display_fill_rect(32 + tw, 58, 3, 26);

  t[1] = 0;

  for(r = 0; r < 4; r++)
  {
    for(c = 0; kb_rows[r][c]; c++)
    {
      t[0] = kb_rows[r][c];

      if(shift && (t[0] >= 'A') && (t[0] <= 'Z'))
        t[0] += 32;

      kb_key(KB_X0 + (int32)(c * KB_KEY_W), KB_Y0 + (int32)(r * KB_KEY_H), KB_KEY_W - 6, t, MIDLEGREY_COLOR, WHITE_COLOR);
    }
  }

  //The last row: Shift, _, Space, Del, Cancel, Save
  r = KB_Y0 + (4 * KB_KEY_H);
  kb_key(KB_X0,            (int32)r, 110, "Shift", shift ? YELLOW_COLOR : MIDLEGREY_COLOR, shift ? BLACK_COLOR : WHITE_COLOR);
  kb_key(KB_X0 + 116,      (int32)r,  70, "_", MIDLEGREY_COLOR, WHITE_COLOR);
  kb_key(KB_X0 + 192,      (int32)r, 180, "Space", MIDLEGREY_COLOR, WHITE_COLOR);
  kb_key(KB_X0 + 378,      (int32)r, 100, "Del", 0x00806020, WHITE_COLOR);
  kb_key(KB_X0 + 484,      (int32)r, 120, "Cancel", 0x00A03030, WHITE_COLOR);
  kb_key(KB_X0 + 610,      (int32)r, 144, "Save", 0x0040C040, BLACK_COLOR);

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

static uint32 dec_keyboard(const char *title, char *text, uint32 max)
{
  uint32 n, shift = 0, r, c;
  int32  x, y, lr = KB_Y0 + (4 * KB_KEY_H);
  char   ch;

  for(n = 0; text[n]; n++);

  tp_i2c_wait_for_touch_release();
  kb_draw(title, text, shift);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x  = xtouch;
    y  = ytouch;
    ch = 0;

    if((y >= KB_Y0) && (y < lr) && (x >= KB_X0) && (x < (KB_X0 + (10 * KB_KEY_W))))
    {
      r  = (uint32)(y - KB_Y0) / KB_KEY_H;
      c  = (uint32)(x - KB_X0) / KB_KEY_W;
      ch = kb_rows[r][c];

      if(shift && (ch >= 'A') && (ch <= 'Z'))
        ch += 32;
    }
    else if((y >= lr) && (y < (lr + KB_KEY_H)))
    {
      x -= KB_X0;

      if(x < 116)        shift ^= 1;
      else if(x < 192)   ch = '_';
      else if(x < 378)   ch = ' ';
      else if(x < 484)
      {
        if(n)
          text[--n] = 0;
      }
      else if(x < 610)
      {
        tp_i2c_wait_for_touch_release();
        return(0);
      }
      else if(n)
      {
        //No blanks at the end
        while(n && (text[n - 1] == ' '))
          text[--n] = 0;

        tp_i2c_wait_for_touch_release();
        return(n != 0);
      }
    }

    if(ch && (n < max) && !((ch == ' ') && !n))
    {
      text[n++] = ch;
      text[n]   = 0;
    }

    kb_draw(title, text, shift);
    tp_i2c_wait_for_touch_release();
  }
}

#endif

//v1.01e0: the keyboard with the case of the letters: a switch Abc (the first letter and each one after a space
//capital, the others small), ABC, abc (kept in the decoder settings); Shift (yellow) makes the next letter capital,
//tapped twice quickly it stays on (SHIFT) until it is tapped again. The letters and digits in a bigger font, the keys
//in soft colours: letters blue, digits teal, signs grey; the bottom row as before
#define KB_CASE_X     560
#define KB_CASE_W     74
#define KB_LETTER     0x00304A70
#define KB_DIGIT      0x00205A60
#define KB_SIGN       MIDLEGREY_COLOR
#define KB_DOUBLE_MS  400
#define KB_LIGHT      0x00505458     //v1.01e2: Shift, _, Space, #+= a bit lighter than the signs

uint8 scope_kb_case = 0;     //v1.01e0: 0 Abc, 1 ABC, 2 abc
uint8 scope_kb_allow_empty = 0;   //v1.01h2: 1 = OK also with an empty text (e.g. deletes the name of a generator memory position)

static void kb_key2(int32 x, int32 y, int32 w, const char *t, uint32 fill, uint32 tc, uint32 big)
{
  display_set_fg_color(fill);
  display_fill_rounded_rect(x, y, w, KB_KEY_H - 6, 4);
  display_set_fg_color(tc);
  display_set_font(big ? &font_5 : &font_3);
  display_text(x + ((w - (int32)scope_text_width(t)) / 2), y + (big ? 13 : 17), (int8 *)t);
}

//Capital for the next letter: Shift, else by the switch (Abc: at the start and after a space)
static uint32 kb_capital(const char *text, uint32 n, uint32 shift)
{
  if(shift)
    return(1);

  if(scope_kb_case == 1)
    return(1);

  if(scope_kb_case == 2)
    return(0);

  return((n == 0) || (text[n - 1] == ' '));
}

#if 0     //v1.01e0 (2): the top row Delete / Abc ABC abc / Backspace, the keys a row lower (below)
static void kb_draw2(const char *title, const char *text, uint32 shift)
{
  static const char *const cn[3] = { "Abc", "ABC", "abc" };
  char   t[4];
  uint32 r, c, n, cap;
  int32  tw;

  for(n = 0; text[n]; n++);

  cap = kb_capital(text, n, shift);

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(0, 0, 800, 480);
  display_set_fg_color(0x00505860);
  display_draw_rect(0, 0, 800, 480);

  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  display_text(16, 14, (int8 *)title);

  //The case switch right of the title
  for(c = 0; c < 3; c++)
  {
    display_set_fg_color((c == scope_kb_case) ? ORANGE_COLOR : MIDLEGREY_COLOR);
    display_fill_rounded_rect(KB_CASE_X + (int32)(c * KB_CASE_W), 6, KB_CASE_W - 4, 32, 3);
    display_set_fg_color((c == scope_kb_case) ? BLACK_COLOR : WHITE_COLOR);
    display_set_font(&font_3);
    display_text(KB_CASE_X + (int32)(c * KB_CASE_W) + ((KB_CASE_W - 4 - (int32)scope_text_width(cn[c])) / 2), 14, (int8 *)cn[c]);
  }

  //The name in its field with a cursor
  display_set_fg_color(0x00182028);
  display_fill_rounded_rect(16, 44, 768, 50, 4);
  display_set_fg_color(0x00505860);
  display_draw_rounded_rect(16, 44, 768, 50, 4);
  display_set_font(&font_5);
  display_set_fg_color(WHITE_COLOR);
  display_text(30, 57, (int8 *)text);
  tw = (int32)scope_text_width(text);
  display_set_fg_color(YELLOW_COLOR);
  display_fill_rect(32 + tw, 58, 3, 26);

  t[1] = 0;

  for(r = 0; r < 4; r++)
  {
    for(c = 0; kb_rows[r][c]; c++)
    {
      uint32 letter, digit;

      t[0]   = kb_rows[r][c];
      letter = (t[0] >= 'A') && (t[0] <= 'Z');
      digit  = (t[0] >= '0') && (t[0] <= '9');

      if(letter && !cap)
        t[0] += 32;

      kb_key2(KB_X0 + (int32)(c * KB_KEY_W), KB_Y0 + (int32)(r * KB_KEY_H), KB_KEY_W - 6, t,
              letter ? KB_LETTER : digit ? KB_DIGIT : KB_SIGN, WHITE_COLOR, 1);
    }
  }

  //The last row: Shift (yellow: the next letter capital; SHIFT: kept on), _, Space, Del, Cancel, Save
  r = KB_Y0 + (4 * KB_KEY_H);
  kb_key2(KB_X0,       (int32)r, 110, (shift == 2) ? "SHIFT" : "Shift", shift ? YELLOW_COLOR : MIDLEGREY_COLOR, shift ? BLACK_COLOR : WHITE_COLOR, 0);
  kb_key2(KB_X0 + 116, (int32)r,  70, "_", KB_SIGN, WHITE_COLOR, 0);
  kb_key2(KB_X0 + 192, (int32)r, 180, "Space", MIDLEGREY_COLOR, WHITE_COLOR, 0);
  kb_key2(KB_X0 + 378, (int32)r, 100, "Del", 0x00806020, WHITE_COLOR, 0);
  kb_key2(KB_X0 + 484, (int32)r, 120, "Cancel", 0x00A03030, WHITE_COLOR, 0);
  kb_key2(KB_X0 + 610, (int32)r, 144, "Save", 0x0040C040, BLACK_COLOR, 0);

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

#endif
//v1.01e0 (2): a new top row of keys: Delete (the whole name) at the left, the case Abc / ABC / abc (the chosen one
//lit) one key left of Backspace (the last character, a bit wider) at the right; the keys of v1.01e0 a row lower; the
//bottom row without Del, Space wider
#define KB_Y1       (KB_Y0 + KB_KEY_H)     //the first row of digits
//#define KB_DEL_W    110
#define KB_DEL_W    (((3 * KB_KEY_W) - 6 - 6) / 2)     //v1.01e6: Delete and #+= together exactly over 1, 2, 3
//#define KB_BS_W     144
//#define KB_BS_X     (KB_X0 + (10 * KB_KEY_W) - 6 - KB_BS_W)
//#define KB_CS_X     (KB_BS_X - KB_KEY_W - (3 * KB_KEY_W))
//v1.01e5: Backspace exactly over 9 and 0, Abc / ABC / abc exactly over 5, 6, 7
#define KB_BS_X     (KB_X0 + (8 * KB_KEY_W))
#define KB_BS_W     ((2 * KB_KEY_W) - 6)
#define KB_CS_X     (KB_X0 + (4 * KB_KEY_W))
//v1.01e1: #+= right of Delete: the rows of letters show signs (as Shift: one sign, tapped twice kept on)
#define KB_SYM_X    (KB_X0 + KB_DEL_W + 6)
//#define KB_SYM_W    110
#define KB_SYM_W    KB_DEL_W     //v1.01e6
static const char *const kb_srows[3] = { "!@#$%^&*()", "<>?\":{}[]\\", "=;'~`|+-./" };
static uint8 kb_sym = 0;     //0 letters, 1 signs for one key, 2 signs kept

//v1.01f6: the text cursor (index of the character it stands before; n = at the end), moved by a tap or a drag in the field
#define KB_FIELD_X    16
#define KB_FIELD_Y    44
#define KB_FIELD_W    768
#define KB_FIELD_H    50
#define KB_TEXT_X     30
static uint32 kb_cur = 0;

//Width of the first k characters of the text in font_5 (the font must be set)
static int32 kb_prefix_w(const char *text, uint32 k)
{
  char   b[64];
  uint32 i;

  for(i = 0; (i < k) && (i < (sizeof(b) - 1)) && text[i]; i++)
    b[i] = text[i];

  b[i] = 0;

  return((int32)scope_text_width(b));
}

//The cursor position nearest to the screen x
static uint32 kb_cur_at(const char *text, int32 x)
{
  uint32 n, k, best = 0;
  int32  d, bd = 0x7FFFFFFF;

  for(n = 0; text[n]; n++);

  display_set_font(&font_5);
  x -= KB_TEXT_X;

  for(k = 0; k <= n; k++)
  {
    d = kb_prefix_w(text, k) - x;

    if(d < 0)
      d = -d;

    if(d < bd)
    {
      bd   = d;
      best = k;
    }
  }

  return(best);
}

//The field with the text and the cursor, drawn into the current screen buffer
static void kb_field(const char *text)
{
  uint32 n;
  int32  cx;

  for(n = 0; text[n]; n++);

  if(kb_cur > n)
    kb_cur = n;

  display_set_fg_color(0x00182028);
  display_fill_rounded_rect(KB_FIELD_X, KB_FIELD_Y, KB_FIELD_W, KB_FIELD_H, 4);
  display_set_fg_color(0x00505860);
  display_draw_rounded_rect(KB_FIELD_X, KB_FIELD_Y, KB_FIELD_W, KB_FIELD_H, 4);
  display_set_font(&font_5);
  display_set_fg_color(WHITE_COLOR);
  display_text(KB_TEXT_X, 57, (int8 *)text);

  //At the end 2 px after the text as before, between characters 1 px left of the next one
  cx = KB_TEXT_X + kb_prefix_w(text, kb_cur) + ((kb_cur == n) ? 2 : -1);
  display_set_fg_color(YELLOW_COLOR);
  display_fill_rect(cx, 58, 2, 26);
}

//Only the field again (the drag of the cursor), offscreen and copied at once
static void kb_field_update(const char *text)
{
  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(KB_FIELD_X - 2, KB_FIELD_Y - 2, KB_FIELD_W + 4, KB_FIELD_H + 4);
  kb_field(text);

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(KB_FIELD_X - 2, KB_FIELD_Y - 2, KB_FIELD_W + 5, KB_FIELD_H + 5);
}

static void kb_draw2(const char *title, const char *text, uint32 shift)
{
  static const char *const cn[3] = { "Abc", "ABC", "abc" };
  char   t[4];
  uint32 r, c, n, cap;
  //int32  tw;     //v1.01f6: the field is drawn by kb_field

  for(n = 0; text[n]; n++);

  if(kb_cur > n)     //v1.01f6
    kb_cur = n;

  //cap = kb_capital(text, n, shift);
  cap = kb_capital(text, kb_cur, shift);     //v1.01f6: by the character before the cursor

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(0, 0, 800, 480);
  display_set_fg_color(0x00505860);
  display_draw_rect(0, 0, 800, 480);

  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  display_text(16, 14, (int8 *)title);

#if 0 //v1.01f6: the field with the cursor at kb_cur (kb_field)
  //The name in its field with a cursor
  display_set_fg_color(0x00182028);
  display_fill_rounded_rect(16, 44, 768, 50, 4);
  display_set_fg_color(0x00505860);
  display_draw_rounded_rect(16, 44, 768, 50, 4);
  display_set_font(&font_5);
  display_set_fg_color(WHITE_COLOR);
  display_text(30, 57, (int8 *)text);
  tw = (int32)scope_text_width(text);
  display_set_fg_color(YELLOW_COLOR);
  display_fill_rect(32 + tw, 58, 3, 26);
#endif
  kb_field(text);     //v1.01f6

  //The top row: Delete, the case, Backspace
  kb_key2(KB_X0, KB_Y0, KB_DEL_W, "Delete", 0x00A03030, WHITE_COLOR, 1);     //v1.01e5: the big font (font_5, the biggest built in)
  //kb_key2(KB_SYM_X, KB_Y0, KB_SYM_W, (kb_sym == 2) ? "#+= lock" : "#+=", kb_sym ? YELLOW_COLOR : MIDLEGREY_COLOR, kb_sym ? BLACK_COLOR : WHITE_COLOR, 0);     //v1.01e1
  //v1.01e2: in the big font (locked: a frame round it)
  //kb_key2(KB_SYM_X, KB_Y0, KB_SYM_W, "#+=", kb_sym ? YELLOW_COLOR : KB_LIGHT, kb_sym ? BLACK_COLOR : WHITE_COLOR, 1);
  //v1.01e3: # + = each on its own, 3 px apart (in the big font they ran together)
  {
    static const char *const sc[3] = { "#", "+", "=" };
    int32 k, tw = 0, sx;

    kb_key2(KB_SYM_X, KB_Y0, KB_SYM_W, "", kb_sym ? YELLOW_COLOR : KB_LIGHT, kb_sym ? BLACK_COLOR : WHITE_COLOR, 1);
    display_set_font(&font_5);

    for(k = 0; k < 3; k++)
      tw += (int32)scope_text_width(sc[k]) + ((k < 2) ? 3 : 0);

    sx = KB_SYM_X + ((KB_SYM_W - tw) / 2);
    display_set_fg_color(kb_sym ? BLACK_COLOR : WHITE_COLOR);

    for(k = 0; k < 3; k++)
    {
      display_text(sx, KB_Y0 + 13, (int8 *)sc[k]);
      sx += (int32)scope_text_width(sc[k]) + 3;
    }
  }

  if(kb_sym == 2)
  {
    display_set_fg_color(ORANGE_COLOR);
    display_draw_rounded_rect(KB_SYM_X - 2, KB_Y0 - 2, KB_SYM_W + 4, KB_KEY_H - 2, 5);
  }

  for(c = 0; c < 3; c++)
    kb_key2(KB_CS_X + (int32)(c * KB_KEY_W), KB_Y0, KB_KEY_W - 6, cn[c], (c == scope_kb_case) ? ORANGE_COLOR : MIDLEGREY_COLOR,
            (c == scope_kb_case) ? BLACK_COLOR : WHITE_COLOR, 0);

  kb_key2(KB_BS_X, KB_Y0, KB_BS_W, "Backspace", 0x00806020, WHITE_COLOR, 1);     //v1.01e5

  t[1] = 0;

  for(r = 0; r < 4; r++)
  {
    for(c = 0; kb_rows[r][c]; c++)
    {
      uint32 letter, digit;

      t[0]   = (kb_sym && r) ? kb_srows[r - 1][c] : kb_rows[r][c];     //v1.01e1: the signs instead of the letters
      letter = (t[0] >= 'A') && (t[0] <= 'Z');
      digit  = (t[0] >= '0') && (t[0] <= '9');

      if(letter && !cap)
        t[0] += 32;

      kb_key2(KB_X0 + (int32)(c * KB_KEY_W), KB_Y1 + (int32)(r * KB_KEY_H), KB_KEY_W - 6, t,
              letter ? KB_LETTER : digit ? KB_DIGIT : KB_SIGN, WHITE_COLOR, 1);
    }
  }

  //The last row: Shift (yellow: the next letter capital; SHIFT: kept on), _, Space, Cancel, Save
  r = KB_Y1 + (4 * KB_KEY_H);
  //v1.01e2: Shift, _ and Space a bit lighter
  //v1.01e5: the bottom row in the big font too
  kb_key2(KB_X0,       (int32)r, 110, (shift == 2) ? "SHIFT" : "Shift", shift ? YELLOW_COLOR : KB_LIGHT, shift ? BLACK_COLOR : WHITE_COLOR, 1);
  kb_key2(KB_X0 + 116, (int32)r,  70, "_", KB_LIGHT, WHITE_COLOR, 1);
  kb_key2(KB_X0 + 192, (int32)r, 286, "Space", KB_LIGHT, WHITE_COLOR, 1);
  kb_key2(KB_X0 + 484, (int32)r, 120, "Cancel", 0x00A03030, WHITE_COLOR, 1);
  kb_key2(KB_X0 + 610, (int32)r, 144, "Save", 0x0040C040, BLACK_COLOR, 1);

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

static uint32 dec_keyboard2(const char *title, char *text, uint32 max);

//v1.01e0: the switch kept on the SD card (decoder sector) when it was changed
static uint32 dec_keyboard(const char *title, char *text, uint32 max)
{
  uint8  c0 = scope_kb_case;
  uint32 r  = dec_keyboard2(title, text, max);

  if(scope_kb_case != c0)
    scope_dec_settings_save();

  return(r);
}

//v1.01g2: the text keyboard for other modules (generator Raw command). Full screen: the caller restores the screen.
//1 when Save was touched.
uint32 scope_text_keyboard(const char *title, char *text, uint32 max)
{
  return(dec_keyboard(title, text, max));
}

#if 0     //v1.01e0 (2): the top row (below)
static uint32 dec_keyboard2(const char *title, char *text, uint32 max)
{
  uint32 n, shift = 0, r, c, tshift = 0;
  int32  x, y, lr = KB_Y0 + (4 * KB_KEY_H);
  char   ch;

  for(n = 0; text[n]; n++);

  tp_i2c_wait_for_touch_release();
  kb_draw2(title, text, shift);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x  = xtouch;
    y  = ytouch;
    ch = 0;

    //The case switch
    if((y < 40) && (x >= KB_CASE_X) && (x < (KB_CASE_X + (3 * KB_CASE_W))))
    {
      scope_kb_case = (uint8)((x - KB_CASE_X) / KB_CASE_W);
      shift = 0;
    }
    else if((y >= KB_Y0) && (y < lr) && (x >= KB_X0) && (x < (KB_X0 + (10 * KB_KEY_W))))
    {
      r  = (uint32)(y - KB_Y0) / KB_KEY_H;
      c  = (uint32)(x - KB_X0) / KB_KEY_W;
      ch = kb_rows[r][c];

      if((ch >= 'A') && (ch <= 'Z'))
      {
        if(!kb_capital(text, n, shift))
          ch += 32;

        //Shift for one letter goes off after it
        if((shift == 1) && (n < max))
          shift = 0;
      }
    }
    else if((y >= lr) && (y < (lr + KB_KEY_H)))
    {
      x -= KB_X0;

      if(x < 116)
      {
        //Shift: off -> one letter; tapped again quickly -> kept on; on -> off
        uint32 now = timer0_get_ticks();

        if(shift == 0)
          shift = 1;
        else if((shift == 1) && ((now - tshift) < KB_DOUBLE_MS))
          shift = 2;
        else
          shift = 0;

        tshift = now;
      }
      else if(x < 192)   ch = '_';
      else if(x < 378)   ch = ' ';
      else if(x < 484)
      {
        if(n)
          text[--n] = 0;
      }
      else if(x < 610)
      {
        tp_i2c_wait_for_touch_release();
        return(0);
      }
      else if(n)
      {
        //No blanks at the end
        while(n && (text[n - 1] == ' '))
          text[--n] = 0;

        tp_i2c_wait_for_touch_release();
        return(n != 0);
      }
    }

    if(ch && (n < max) && !((ch == ' ') && !n))
    {
      text[n++] = ch;
      text[n]   = 0;
    }

    kb_draw2(title, text, shift);
    tp_i2c_wait_for_touch_release();
  }
}
#endif
#if 0 //v1.01f6: the text cursor (tap / drag in the field), typing and Backspace at the cursor (below)
static uint32 dec_keyboard2(const char *title, char *text, uint32 max)
{
  uint32 n, shift = 0, r, c, tshift = 0, tsym = 0;

  kb_sym = 0;
  int32  x, y, lr = KB_Y1 + (4 * KB_KEY_H);     //v1.01e0 (2): the keys a row lower
  char   ch;

  for(n = 0; text[n]; n++);

  tp_i2c_wait_for_touch_release();
  kb_draw2(title, text, shift);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x  = xtouch;
    y  = ytouch;
    ch = 0;

    //v1.01e0 (2): the top row: Delete (all), the case, Backspace (the last character)
    if((y >= KB_Y0) && (y < KB_Y1))
    {
      if((x >= KB_X0) && (x < (KB_X0 + KB_DEL_W)))
      {
        n = 0;
        text[0] = 0;
      }
      else if((x >= KB_SYM_X) && (x < (KB_SYM_X + KB_SYM_W)))
      {
        //v1.01e1: #+=: off -> one sign; tapped again quickly -> kept; on -> the letters
        uint32 now = timer0_get_ticks();

        if(kb_sym == 0)
          kb_sym = 1;
        else if((kb_sym == 1) && ((now - tsym) < KB_DOUBLE_MS))
          kb_sym = 2;
        else
          kb_sym = 0;

        tsym = now;
      }
      else if((x >= KB_CS_X) && (x < (KB_CS_X + (3 * KB_KEY_W))))
      {
        scope_kb_case = (uint8)((x - KB_CS_X) / KB_KEY_W);
        shift = 0;
      }
      else if((x >= KB_BS_X) && n)
        text[--n] = 0;
    }
    else if((y >= KB_Y1) && (y < lr) && (x >= KB_X0) && (x < (KB_X0 + (10 * KB_KEY_W))))
    {
      r  = (uint32)(y - KB_Y1) / KB_KEY_H;
      c  = (uint32)(x - KB_X0) / KB_KEY_W;
      ch = kb_rows[r][c];

      //v1.01e1: a sign (one only unless kept)
      if(kb_sym && r)
      {
        ch = kb_srows[r - 1][c];

        if((kb_sym == 1) && (n < max))
          kb_sym = 0;
      }

      if((ch >= 'A') && (ch <= 'Z'))
      {
        if(!kb_capital(text, n, shift))
          ch += 32;

        //Shift for one letter goes off after it
        if((shift == 1) && (n < max))
          shift = 0;
      }
    }
    else if((y >= lr) && (y < (lr + KB_KEY_H)))
    {
      x -= KB_X0;

      if(x < 116)
      {
        //Shift: off -> one letter; tapped again quickly -> kept on; on -> off
        uint32 now = timer0_get_ticks();

        if(shift == 0)
          shift = 1;
        else if((shift == 1) && ((now - tshift) < KB_DOUBLE_MS))
          shift = 2;
        else
          shift = 0;

        tshift = now;
      }
      else if(x < 192)   ch = '_';
      else if(x < 484)   ch = ' ';     //v1.01e0 (2): Space up to Cancel (Del is Backspace of the top row)
      else if(x < 610)
      {
        tp_i2c_wait_for_touch_release();
        return(0);
      }
      else if(n)
      {
        //No blanks at the end
        while(n && (text[n - 1] == ' '))
          text[--n] = 0;

        tp_i2c_wait_for_touch_release();
        return(n != 0);
      }
    }

    if(ch && (n < max) && !((ch == ' ') && !n))
    {
      text[n++] = ch;
      text[n]   = 0;
    }

    kb_draw2(title, text, shift);
    tp_i2c_wait_for_touch_release();
  }
}

#endif
//v1.01f6: as v1.01e1, with the text cursor kb_cur: a tap in the field puts it to the nearest place between the characters,
//a drag moves it (only the field is redrawn); typing inserts and Backspace deletes before the cursor
static uint32 dec_keyboard2(const char *title, char *text, uint32 max)
{
  uint32 n, i, shift = 0, r, c, tshift = 0, tsym = 0;

  kb_sym = 0;
  int32  x, y, lr = KB_Y1 + (4 * KB_KEY_H);
  char   ch;

  for(n = 0; text[n]; n++);

  kb_cur = n;

  tp_i2c_wait_for_touch_release();
  kb_draw2(title, text, shift);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x  = xtouch;
    y  = ytouch;
    ch = 0;

    //The field: the cursor follows the finger until it is lifted
    if((y >= (KB_FIELD_Y - 4)) && (y < (KB_FIELD_Y + KB_FIELD_H + 4)))
    {
      while(havetouch)
      {
        i = kb_cur_at(text, xtouch);

        if(i != kb_cur)
        {
          kb_cur = i;
          kb_field_update(text);
        }

        tp_i2c_read_status();
      }

      //The case Abc depends on the character before the cursor: the keys again
      kb_draw2(title, text, shift);
      continue;
    }

    //The top row: Delete (all), the case, Backspace (the character before the cursor)
    if((y >= KB_Y0) && (y < KB_Y1))
    {
      if((x >= KB_X0) && (x < (KB_X0 + KB_DEL_W)))
      {
        n = 0;
        kb_cur = 0;
        text[0] = 0;
      }
      else if((x >= KB_SYM_X) && (x < (KB_SYM_X + KB_SYM_W)))
      {
        //#+=: off -> one sign; tapped again quickly -> kept; on -> the letters
        uint32 now = timer0_get_ticks();

        if(kb_sym == 0)
          kb_sym = 1;
        else if((kb_sym == 1) && ((now - tsym) < KB_DOUBLE_MS))
          kb_sym = 2;
        else
          kb_sym = 0;

        tsym = now;
      }
      else if((x >= KB_CS_X) && (x < (KB_CS_X + (3 * KB_KEY_W))))
      {
        scope_kb_case = (uint8)((x - KB_CS_X) / KB_KEY_W);
        shift = 0;
      }
      else if((x >= KB_BS_X) && kb_cur)
      {
        for(i = kb_cur - 1; i < n; i++)
          text[i] = text[i + 1];

        n--;
        kb_cur--;
      }
    }
    else if((y >= KB_Y1) && (y < lr) && (x >= KB_X0) && (x < (KB_X0 + (10 * KB_KEY_W))))
    {
      r  = (uint32)(y - KB_Y1) / KB_KEY_H;
      c  = (uint32)(x - KB_X0) / KB_KEY_W;
      ch = kb_rows[r][c];

      //A sign (one only unless kept)
      if(kb_sym && r)
      {
        ch = kb_srows[r - 1][c];

        if((kb_sym == 1) && (n < max))
          kb_sym = 0;
      }

      if((ch >= 'A') && (ch <= 'Z'))
      {
        if(!kb_capital(text, kb_cur, shift))
          ch += 32;

        //Shift for one letter goes off after it
        if((shift == 1) && (n < max))
          shift = 0;
      }
    }
    else if((y >= lr) && (y < (lr + KB_KEY_H)))
    {
      x -= KB_X0;

      if(x < 116)
      {
        //Shift: off -> one letter; tapped again quickly -> kept on; on -> off
        uint32 now = timer0_get_ticks();

        if(shift == 0)
          shift = 1;
        else if((shift == 1) && ((now - tshift) < KB_DOUBLE_MS))
          shift = 2;
        else
          shift = 0;

        tshift = now;
      }
      else if(x < 192)   ch = '_';
      else if(x < 484)   ch = ' ';
      else if(x < 610)
      {
        tp_i2c_wait_for_touch_release();
        return(0);
      }
#if 0 //v1.01h2: an empty text can be confirmed when the caller allows it (scope_kb_allow_empty)
      else if(n)
      {
        //No blanks at the end
        while(n && (text[n - 1] == ' '))
          text[--n] = 0;

        tp_i2c_wait_for_touch_release();
        return(n != 0);
      }
#endif
      else if(n || scope_kb_allow_empty)     //v1.01h2
      {
        //No blanks at the end
        while(n && (text[n - 1] == ' '))
          text[--n] = 0;

        tp_i2c_wait_for_touch_release();
        return((n != 0) || scope_kb_allow_empty);
      }
    }

    //Inserted at the cursor (no blank at the start of the text)
    if(ch && (n < max) && !((ch == ' ') && !kb_cur))
    {
      for(i = n + 1; i > kb_cur; i--)
        text[i] = text[i - 1];

      text[kb_cur++] = ch;
      n++;
    }

    kb_draw2(title, text, shift);
    tp_i2c_wait_for_touch_release();
  }
}
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d9: names edited from the List (a tapped row: Edit name / Delete name in the title band) and written into the
//files of \chips: IR keys (KEY= of the remote; no remote for the address: a new file "<protocol> 0x<address>"), CAN IDs
//and LIN IDs (ID= of the chosen file, else a new user.txt), I2C registers (REG= of the chip of the address, else a new
//file u<address>.txt; the register: the first byte written after the address)
#define DN_IR       1
#define DN_CAN      2
#define DN_LIN      3
#define DN_I2C      4

typedef struct
{
  uint32 kind, code, ext, isnew, max, dev;
  char   path[48];
  char   key[8];
  char   cur[24];
  char   head[200];       //the first lines of a new file
} DECNAME;

static char dec_nout[16384];

//The name file of a row, 0 when the row has none
static uint32 dec_name_target(uint32 e, DECNAME *t)
{
  const I2CEVENT *ev = &i2c_ev[e];
  char   *p, *end;
  uint32  k, i;

  memset(t, 0, sizeof(DECNAME));

  if(e >= i2c_nev)
    return(0);

  end = t->head + sizeof(t->head) - 1;

  if((scope_dec_proto == DEC_IR) && (ev->type == DEC_EV_IRFRAME) && !(ev->flags & (IR_FL_UNKNOWN | IR_FL_NOPREV)) && (ev->line >= 2))
  {
    t->kind = DN_IR;
    t->code = ev->a10;
    t->max  = IR_KNAME - 1;
    i2c_str(t->key, "KEY", t->key + 7);

    if((irx[e].rem >= 0) && ((uint32)irx[e].rem < irr_n) && irr[irx[e].rem].file[0])
    {
      i2c_str(i2c_str(t->path, IR_FOLDER "\\", t->path + 47), irr[irx[e].rem].file, t->path + 47);

      if(ir_key_name(e))
        i2c_str(t->cur, ir_key_name(e), t->cur + 23);
    }
    else
    {
      //A new remote: <the first 4 letters of the protocol><address>.txt, named "<protocol> 0x<address>"
      const char *pn = ir_pname(ev->line);
      char  fn[16], *q = fn;

      for(i = 0; pn[i] && ((q - fn) < 4); i++)
      {
        char c = pn[i];

        if((c >= 'A') && (c <= 'Z')) c += 32;
        if(((c >= 'a') && (c <= 'z')) || ((c >= '0') && (c <= '9'))) *q++ = c;
      }

      q = xc_hex(q, ev->v16);
      i2c_str(q, ".txt", fn + 15);
      i2c_str(i2c_str(t->path, IR_FOLDER "\\", t->path + 47), fn, t->path + 47);

      p = i2c_str(t->head, "# v1.01d9: made from the List of the decoder\r\nNAME=", end);
      p = i2c_str(p, pn, end);
      p = i2c_str(p, " 0x", end);
      p = xc_hex(p, ev->v16);
      p = i2c_str(p, "\r\nSHORT=", end);
      fn[7] = 0;
      for(i = 0; fn[i] && (fn[i] != '.'); i++);
      fn[i] = 0;
      p = i2c_str(p, fn, end);
      p = i2c_str(p, "\r\nCAT=User\r\nPROTO=", end);
      p = i2c_str(p, pn, end);
      p = i2c_str(p, "\r\nADDR=", end);
      p = xc_hex(p, ev->v16);
      i2c_str(p, "\r\n", end);
      t->isnew = 1;
    }

    return(1);
  }

  if(((scope_dec_proto == DEC_CAN) && (ev->type == DEC_EV_CANFIELD) && (ev->addr == CAN_F_ID)) ||
     ((scope_dec_proto == DEC_LIN) && (ev->type == DEC_EV_LINBYTE) && (ev->addr == 1)))
  {
    uint32 can = (scope_dec_proto == DEC_CAN), kind = can ? XC_CAN : XC_LIN, first = xc_first(kind), c;

    if(xc_loaded != (int32)kind)
      xc_load(kind);

    c = *xc_choice(kind);
    t->kind = can ? DN_CAN : DN_LIN;
    t->code = can ? can_ev_id(ev) : (ev->value & 0x3Fu);
    t->ext  = can && (ev->flags & CAN_FL_EXT);
    t->max  = I2CD_RNAME - 1;
    i2c_str(t->key, "ID", t->key + 7);

    if((c >= first) && ((c - first) < xc_n) && xc[c - first].file[0])
    {
      const XCCHIP *x = &xc[c - first];

      i2c_str(i2c_str(i2c_str(t->path, can ? "\\chips\\can\\" : "\\chips\\lin\\", t->path + 47), x->file, t->path + 47), "", t->path + 47);

      for(k = 0; k < x->ncmd; k++)
        if((x->cmd[k].id & 0x1FFFFFFF) == t->code)
          i2c_str(t->cur, x->cmd[k].name, t->cur + 23);
    }
    else
    {
      i2c_str(t->path, can ? "\\chips\\can\\user.txt" : "\\chips\\lin\\user.txt", t->path + 47);
      i2c_str(t->head, can ? "# v1.01d9: made from the List of the decoder\r\nNAME=User CAN IDs\r\nSHORT=USERCAN\r\n" :
                             "# v1.01d9: made from the List of the decoder\r\nNAME=User LIN IDs\r\nSHORT=USERLIN\r\nCAT=User\r\n", end);
      t->isnew = 1;
    }

    return(1);
  }

  //I2C: the first data byte written after the address is the register
  if((scope_dec_proto == DEC_I2C) && (ev->type == I2C_EV_BYTE) && !ev->addr && (e > 0) && (i2c_ev[e - 1].type == I2C_EV_BYTE) &&
     (i2c_ev[e - 1].addr == 1) && !(i2c_ev[e - 1].value & 1))
  {
    int32 ci;

    t->kind = DN_I2C;
    t->code = ev->value;
    t->dev  = i2c_ev[e - 1].value >> 1;
    t->max  = I2CD_RNAME - 1;
    i2c_str(t->key, "REG", t->key + 7);

    if(!i2cd_n)
      scope_i2c_load_chips();

    ci = i2cd_for(t->dev);

    if((ci >= 0) && i2cd[ci].file[0])
    {
      i2c_str(i2c_str(t->path, "\\chips\\i2c\\", t->path + 47), i2cd[ci].file, t->path + 47);

      for(k = 0; k < i2cd[ci].nregs; k++)
        if(i2cd[ci].regs[k].reg == t->code)
          i2c_str(t->cur, i2cd[ci].regs[k].name, t->cur + 23);
    }
    else
    {
      char fn[16];

      p = i2c_str(fn, "u", fn + 15);
      p = xc_hex(p, t->dev);
      i2c_str(p, ".txt", fn + 15);
      i2c_str(i2c_str(t->path, "\\chips\\i2c\\", t->path + 47), fn, t->path + 47);

      p = i2c_str(t->head, "# v1.01d9: made from the List of the decoder\r\nNAME=User chip 0x", end);
      p = xc_hex(p, t->dev);
      p = i2c_str(p, "\r\nSHORT=U", end);
      p = xc_hex(p, t->dev);
      p = i2c_str(p, "\r\nADDR=", end);
      p = xc_hex(p, t->dev);
      i2c_str(p, "\r\nAUTO=1\r\nREGADDR=1\r\n", end);
      t->isnew = 1;
    }

    return(1);
  }

  return(0);
}

static uint32 dec_name_can(uint32 e)
{
  DECNAME t;

  return(dec_name_target(e, &t));
}

//The line of the code in the file: KEY=code,name[,the rest kept]; deleted (del) or replaced; added when not there.
//1 when written
static uint32 dec_name_write(const DECNAME *t, const char *name, uint32 del)
{
  FIL    fp;
  UINT   br = 0, bw;
  char  *s = ir_file_buf, *o = dec_nout, *oe = dec_nout + sizeof(dec_nout) - 4, *ls, *le, *k, *v, *rest;
  uint32 found = 0, x, i;

  if(f_open(&fp, t->path, FA_READ) == FR_OK)
  {
    if(f_read(&fp, ir_file_buf, sizeof(ir_file_buf) - 1, &br) != FR_OK)
      br = 0;

    f_close(&fp);

    //A file longer than the buffer is not written (it would be cut)
    if(br >= (sizeof(ir_file_buf) - 1))
      return(0);
  }
  else if(del)
    return(0);
  else
    o = i2c_str(o, t->head, oe);

  ir_file_buf[br] = 0;

  //Each line: the one of the code changed, the others as they are
  while(*s)
  {
    ls = s;

    while(*s && (*s != '\n'))
      s++;

    le = s;

    if(*s)
      s++;

    //The key, then the code (hex) before the first comma
    for(k = ls; (k < le) && (*k == ' '); k++);

    for(i = 0; t->key[i] && (k + i < le); i++)
    {
      char a = k[i];

      if((a >= 'a') && (a <= 'z')) a -= 32;
      if(a != t->key[i]) break;
    }

    v = k + i;

    while((v < le) && (*v == ' '))
      v++;

    if(!t->key[i] && (v < le) && (*v == '='))
    {
      char num[12];
      uint32 n = 0;

      for(v++; (v < le) && (*v == ' '); v++);
      for(; (v < le) && (*v != ',') && (*v != '\r') && (n < 11); v++) num[n++] = *v;
      num[n] = 0;

      if(n && i2cd_hexval(num, &x) && ((x & 0x1FFFFFFF) == t->code))
      {
        found = 1;

        if(del)
          continue;

        //key=code,name and the fields after the name (REG type, CAN EXT)
        for(rest = v; (rest < le) && (*rest == ','); rest++);
        while((rest < le) && (*rest != ',') && (*rest != '\r')) rest++;

        for(i = 0; (ls + i) < v; i++)
          if(o < oe) *o++ = ls[i];

        o = i2c_str(o, ",", oe);
        o = i2c_str(o, name, oe);

        for(; (rest < le) && (*rest != '\r'); rest++)
          if(o < oe) *o++ = *rest;

        o = i2c_str(o, "\r\n", oe);
        continue;
      }
    }

    for(i = 0; (ls + i) < s; i++)
      if(o < oe) *o++ = ls[i];

    //The last line without its end
    if((le == s) && (s > ls) && (o < oe))
      o = i2c_str(o, "\r\n", oe);
  }

  if(!found && !del)
  {
    o = i2c_str(o, t->key, oe);
    o = i2c_str(o, (t->code < 0x10) ? "=0" : "=", oe);     //two digits at least
    o = xc_hex(o, t->code);
    o = i2c_str(o, ",", oe);
    o = i2c_str(o, name, oe);

    if(t->kind == DN_I2C)
      o = i2c_str(o, ",HEX", oe);
    else if(t->ext && (t->code <= 0x7FF))
      o = i2c_str(o, ",EXT", oe);

    o = i2c_str(o, "\r\n", oe);
  }

  if(!found && del)
    return(0);

  //The folder of the file (a new remote / chip)
  f_mkdir("\\chips");
  //v1.01e1: the IR remotes in \\ir_remotes
  f_mkdir((t->kind == DN_IR) ? IR_FOLDER : (t->kind == DN_CAN) ? "\\chips\\can" : (t->kind == DN_LIN) ? "\\chips\\lin" : "\\chips\\i2c");

  if(f_open(&fp, t->path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
    return(0);

  bw = 0;
  f_write(&fp, dec_nout, (UINT)(o - dec_nout), &bw);
  f_close(&fp);
  return(bw == (UINT)(o - dec_nout));
}

//After a change: the files read again (a new CAN / LIN file chosen), the rows decoded and named again
static void dec_name_reload(const DECNAME *t)
{
  uint32 i, kind;
  const char *fn;

  if(t->kind == DN_IR)
    ir_files_load();
  else if(t->kind == DN_I2C)
    scope_i2c_load_chips();
  else
  {
    kind = (t->kind == DN_CAN) ? XC_CAN : XC_LIN;
    xc_load(kind);

    if(t->isnew)
    {
      for(fn = t->path; *fn; fn++);
      while((fn > t->path) && (fn[-1] != '\\')) fn--;

      for(i = 0; i < xc_n; i++)
        if(i2cd_streq(xc[i].file, fn))
        {
          *xc_choice(kind) = (uint8)(i + xc_first(kind));
          xc_keep(kind);
        }
    }
  }
}

//Edit (del 0) or Delete (del 1) the name of the row e: 1 when the file changed
static uint32 dec_name_edit(uint32 e, uint32 del)
{
  DECNAME t;
  char    name[24], title[80], *p;

  if(!dec_name_target(e, &t))
    return(0);

  if(del)
  {
    if(!t.cur[0] || !dec_name_write(&t, "", 1))
    {
      i2c_str(i2ct_status, t.cur[0] ? "Delete failed" : "No name to delete", i2ct_status + 47);
      return(0);
    }

    p = i2c_str(i2ct_status, "Deleted ", i2ct_status + 47);
    i2c_str(p, t.cur, i2ct_status + 47);
    dec_name_reload(&t);
    return(1);
  }

  i2c_str(name, t.cur, name + t.max);
  p = i2c_str(title, "Name of ", title + 79);
  p = i2c_str(p, t.key, title + 79);
  p = i2c_str(p, " 0x", title + 79);
  p = xc_hex(p, t.code);
  p = i2c_str(p, " in ", title + 79);
  i2c_str(p, t.path, title + 79);

  if(!dec_keyboard(title, name, t.max))
    return(0);

  if(!dec_name_write(&t, name, 0))
  {
    i2c_str(i2ct_status, "Save failed (SD card?)", i2ct_status + 47);
    return(0);
  }

  p = i2c_str(i2ct_status, "Saved ", i2ct_status + 47);
  i2c_str(p, name, i2ct_status + 47);
  dec_name_reload(&t);
  return(1);
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01e1: Settings > Files & USB > IR remotes. Export copies every remote file of \ir_remotes into \ir_export. Import
//takes the remote files of \ir_import into \ir_remotes: a remote not there (its PROTO and ADDR) as a new file, the keys
//of one that is there added to its file; a key with the same name is skipped, nothing is deleted; a key with the same
//command and another name asks: Keep (this one), Replace (this one), All (replace this one and the rest). The result
//in msg (48 characters)
#define IRIO_EXPORT   "\\ir_export"
#define IRIO_IMPORT   "\\ir_import"

static IRREMOTE irio_imp;

//The .txt files of a folder (README.txt not), one after the other: 1 and its name in fn while there is one
static uint32 irio_next(DIR *dir, char *fn)
{
  FILINFO fno;
  uint32  len;

  while((f_readdir(dir, &fno) == FR_OK) && fno.fname[0])
  {
    if(fno.fattrib & AM_DIR)
      continue;

    for(len = 0; fno.fname[len]; len++);

    if((len < 5) || (len > 30) || !i2cd_streq(&fno.fname[len - 4], ".txt") || i2cd_streq(fno.fname, "README.txt"))
      continue;

    i2c_str(fn, fno.fname, fn + 31);
    return(1);
  }

  return(0);
}

//A file into ir_file_buf: its length, -1 when it cannot be read or is too long
static int32 irio_read(const char *folder, const char *fn)
{
  FIL  fp;
  UINT br = 0;
  char path[64];

  i2c_str(i2c_str(i2c_str(path, folder, path + 63), "\\", path + 63), fn, path + 63);

  if(f_open(&fp, path, FA_READ) != FR_OK)
    return(-1);

  if(f_read(&fp, ir_file_buf, sizeof(ir_file_buf) - 1, &br) != FR_OK)
    br = 0;

  f_close(&fp);

  if(br >= (sizeof(ir_file_buf) - 1))
    return(-1);

  ir_file_buf[br] = 0;
  return((int32)br);
}

static uint32 irio_write(const char *folder, const char *fn, const char *data, uint32 len)
{
  FIL  fp;
  UINT bw = 0;
  char path[64];

  i2c_str(i2c_str(i2c_str(path, folder, path + 63), "\\", path + 63), fn, path + 63);

  if(f_open(&fp, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
    return(0);

  f_write(&fp, data, len, &bw);
  f_close(&fp);
  return(bw == len);
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01e8: the calibrations' service: the device name (Settings > Service), the number of the calibration logs, the
//channels without a clean ADC stage (a mark at 200 MSa/s), a box of three lines, and \cal_log.txt (appended)
static char   dev_name[18];
static uint16 cal_count = 0;
static uint8  adc_dirty = 0;     //bit 0 CH1, bit 1 CH2: no clean ADC capture stage at the last ADC timing calibration

const char *scope_device_name(void)        { return(dev_name); }
uint32 scope_cal_count(void)               { return(cal_count); }
uint32 scope_adc_dirty(void)               { return(adc_dirty); }

void scope_adc_dirty_set(uint32 mask)
{
  adc_dirty = (uint8)(mask & 3);
  scope_dec_settings_save();
}

//The keyboard for the device name: 1 when it was saved
uint32 scope_device_name_edit(void)
{
  char t[18];

  i2c_str(t, dev_name, t + 16);

  if(!dec_keyboard("Device name (in cal_log.txt, up to 16 characters)", t, 16))
    return(0);

  i2c_str(dev_name, t, dev_name + 16);
  scope_dec_settings_save();
  return(1);
}

//A box of three lines (l1 white, l2 in c2, l3 yellow, empty lines left out) with Close, sized to its texts, the screen
//under it kept in displaybuffertmp (free while a calibration runs) and put back
void scope_msg_box3(const char *l1, const char *l2, const char *l3, uint32 frame, uint32 c2)
{
  const char *ln[3] = { l1, l2, l3 };
  uint32 lc[3] = { WHITE_COLOR, c2, YELLOW_COLOR };
  int32  tw, w = 0, h, x, y, bw, bh = 40, k, n = 0, ly;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_font(&font_3);

  for(k = 0; k < 3; k++)
  {
    if(ln[k] && ln[k][0])
    {
      n++;
      tw = (int32)scope_text_width(ln[k]);
      if(tw > w) w = tw;
    }
  }

  bw = (int32)scope_text_width("Close") + 40;
  if(w < bw) w = bw;
  w += 48;
  if(w > 790) w = 790;
  h  = 24 + (n * 28) + 12 + bh + 24;
  x  = 400 - (w / 2);
  y  = 240 - (h / 2);

  display_set_destination_buffer(displaybuffertmp);
  display_copy_rect_from_screen(x, y, w + 1, h + 1);

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rounded_rect(x, y, w, h, 8);
  display_set_fg_color(frame);
  display_draw_rounded_rect(x, y, w, h, 8);
  display_draw_rounded_rect(x + 1, y + 1, w - 2, h - 2, 7);

  for(k = 0, ly = y + 24; k < 3; k++)
  {
    if(!ln[k] || !ln[k][0])
      continue;

    display_set_fg_color(lc[k]);
    display_text(x + ((w - (int32)scope_text_width(ln[k])) / 2), ly, (int8 *)ln[k]);
    ly += 28;
  }

  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(x + ((w - bw) / 2), y + h - 24 - bh, bw, bh, 4);
  display_set_fg_color(WHITE_COLOR);
  display_text(x + ((w - (int32)scope_text_width("Close")) / 2), y + h - 24 - bh + 11, "Close");

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(havetouch && ((int32)ytouch >= (y + h - 30 - bh)) && ((int32)ytouch < (y + h - 18)) && ((int32)xtouch >= (x + ((w - bw) / 2) - 10)) &&
       ((int32)xtouch < (x + ((w + bw) / 2) + 10)))
      break;
  }

  tp_i2c_wait_for_touch_release();
  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(x, y, w + 1, h + 1);
}

//The serial number of the FAT volume (its boot sector: the first partition of the MBR, or sector 0 itself), 0 none
static uint32 cal_volume_serial(void)
{
  static uint8 b[512];
  uint32 lba = 0;

  if(sd_card_read(0, 1, b) != SD_OK)
    return(0);

  //An MBR (not a boot sector with its jump): the first partition
  if((b[0] != 0xEB) && (b[0] != 0xE9))
  {
    lba = b[0x1C6] | (b[0x1C7] << 8) | (b[0x1C8] << 16) | ((uint32)b[0x1C9] << 24);

    if(!lba || (sd_card_read(lba, 1, b) != SD_OK))
      return(0);
  }

  //FAT32: "FAT32" at 0x52, its serial at 0x43; FAT12 / 16 at 0x27
  if((b[0x52] == 'F') && (b[0x53] == 'A') && (b[0x54] == 'T') && (b[0x55] == '3'))
    return(b[0x43] | (b[0x44] << 8) | (b[0x45] << 16) | ((uint32)b[0x46] << 24));

  return(b[0x27] | (b[0x28] << 8) | (b[0x29] << 16) | ((uint32)b[0x2A] << 24));
}

//v1.01f3: for the diagnostics (SD & system tab)
uint32 scope_sd_volume_serial(void)
{
  return(cal_volume_serial());
}

static void cal_put(FIL *fp, const char *s)
{
  UINT bw;
  uint32 n;

  for(n = 0; s[n]; n++);
  f_write(fp, s, n, &bw);
}

static char *cal_hex8(char *p, uint32 v)
{
  int32 k;

  for(k = 28; k >= 0; k -= 4)
    *p++ = "0123456789ABCDEF"[(v >> k) & 15];

  *p = 0;
  return(p);
}

extern uint32 cardcid[4];

//One entry: "#n  what  fw  time  device", the FPGA, the SD card (volume serial, CID), the temperature, the lines
void scope_cal_log(const char *what, const char *l1, const char *l2, const char *l3)
{
  FIL    fp;
  char   t[160], *p, *end = t + 159;
  int32  q;
  uint32 fam = fpgasettings.fpga_version >> 12, k;
  static const char *const famname[5] = { "?", "FNIRSI", "EF2L45", "AL3", "EP4" };

  if(f_open(&fp, "\\cal_log.txt", FA_OPEN_APPEND | FA_WRITE) != FR_OK)
    return;

  cal_count++;
  scope_dec_settings_save();

  p = i2c_str(t, "#", end);
  p = scope_print_decimal(p, cal_count, 0, 0);
  p = i2c_str(p, "  ", end);
  p = i2c_str(p, what, end);
  p = i2c_str(p, "  fw ", end);
  p = i2c_str(p, VERSION_STRING, end);
  p = i2c_str(p, "  ", end);

  //The time only with the clock chip there and switched on
  if(onoffRTC && rtc_present)
  {
    rtc_read_regs(dec_rtc);
    p = dec_rtc_stamp(p);
  }
  else
    p = i2c_str(p, "no RTC", end);

  p = i2c_str(p, "  device \"", end);
  p = i2c_str(p, dev_name[0] ? dev_name : "-", end);
  i2c_str(p, "\"\r\n", end);
  cal_put(&fp, t);

  //The FPGA, the SD card
  p = i2c_str(t, "  FPGA ", end);
  p = i2c_str(p, famname[(fam < 5) ? fam : 0], end);
  p = i2c_str(p, " 0x", end);
  {
    char h[10];

    cal_hex8(h, fpgasettings.fpga_version);     //the 16 bits: the last 4 digits
    p = i2c_str(p, &h[4], end);
  }
  p = i2c_str(p, "  SD volume ", end);
  p = cal_hex8(p, cal_volume_serial());
  p = i2c_str(p, "  CID", end);

  for(k = 0; k < 4; k++)
  {
    p = i2c_str(p, " ", end);
    p = cal_hex8(p, cardcid[k]);
  }

  i2c_str(p, "\r\n", end);
  cal_put(&fp, t);

  //The temperature of the DS3231 (when there)
  if(rtc_temperature_q(&q))
  {
    p = i2c_str(t, "  temperature ", end);

    if(q < 0)
    {
      *p++ = '-';
      q = -q;
    }

    p = scope_print_decimal(p, q / 4, 0, 0);
    *p++ = '.';
    p = scope_print_decimal(p, (q & 3) * 25, 0, 0);
    i2c_str(p, " C\r\n", end);
    cal_put(&fp, t);
  }

  //The result
  if(l1 && l1[0]) { cal_put(&fp, "  "); cal_put(&fp, l1); cal_put(&fp, "\r\n"); }
  if(l2 && l2[0]) { cal_put(&fp, "  "); cal_put(&fp, l2); cal_put(&fp, "\r\n"); }
  if(l3 && l3[0]) { cal_put(&fp, "  "); cal_put(&fp, l3); cal_put(&fp, "\r\n"); }

  cal_put(&fp, "\r\n");
  f_close(&fp);
}

//v1.01e5: a box for a longer action, shown at once: the title, "Exporting..." with the progress ("5 / 12"); then the
//result in the same box (green / red) and Close. Only its own area is drawn and put back (the screen under it in
//displaybuffer2: the conflict boxes of the import use displaybuffer3)
static int32  busy_x, busy_y, busy_w, busy_h;
static uint32 busy_frame, busy_open = 0;
static uint16 *busy_buf = 0;     //v1.01e6: where the screen under the box is kept (displaybuffer2, the List: displaybuffer4)

void scope_busy_buffer(uint16 *buf)
{
  busy_buf = buf;
}

//v1.01e6: the box closed without a Close (the next step shows its own window); its area put back
void scope_busy_close(void)
{
  if(!busy_open)
    return;

  display_set_source_buffer(busy_buf ? busy_buf : displaybuffer2);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(busy_x, busy_y, busy_w + 1, busy_h + 1);
  busy_open = 0;
  busy_buf  = 0;
}

uint32 scope_busy_is_open(void)
{
  return(busy_open);
}
static char   busy_text[40];

#define BUSY_LINE_Y   52
#define BUSY_BH       40

static void busy_line(const char *t, uint32 color)
{
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(busy_x + 6, busy_y + BUSY_LINE_Y - 2, busy_w - 12, 24);
  display_set_font(&font_3);
  display_set_fg_color(color);
  display_text(busy_x + ((busy_w - (int32)scope_text_width(t)) / 2), busy_y + BUSY_LINE_Y, (int8 *)t);
}

void scope_busy_open(const char *title, const char *doing, uint32 frame)
{
  int32 tw;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_font(&font_3);
  tw = (int32)scope_text_width(title);

  //Room for the longest result ("3 remotes, 24 keys added, 2 conflicts, 1 bad")
  busy_w = ((tw > 400) ? tw : 400) + 48;
  busy_h = 24 + 18 + 28 + 20 + BUSY_BH + 24;
  busy_x = 400 - (busy_w / 2);
  busy_y = 240 - (busy_h / 2);
  busy_frame = frame;
  busy_open  = 1;
  i2c_str(busy_text, doing, busy_text + 39);

  display_set_destination_buffer(busy_buf ? busy_buf : displaybuffer2);
  display_copy_rect_from_screen(busy_x, busy_y, busy_w + 1, busy_h + 1);

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rounded_rect(busy_x, busy_y, busy_w, busy_h, 8);
  display_set_fg_color(frame);
  display_draw_rounded_rect(busy_x, busy_y, busy_w, busy_h, 8);
  display_draw_rounded_rect(busy_x + 1, busy_y + 1, busy_w - 2, busy_h - 2, 7);
  display_set_fg_color(WHITE_COLOR);
  display_text(busy_x + ((busy_w - tw) / 2), busy_y + 24, (int8 *)title);
  busy_line(doing, YELLOW_COLOR);
}

//"Exporting... 5 / 12"
void scope_busy_progress(uint32 done, uint32 total)
{
  char t[64], *p;

  if(!busy_open)
    return;

  p = i2c_str(t, busy_text, t + 63);
  p = i2c_str(p, "  ", t + 63);
  p = scope_print_decimal(p, (int32)done, 0, 0);
  p = i2c_str(p, " / ", t + 63);
  scope_print_decimal(p, (int32)total, 0, 0);
  busy_line(t, YELLOW_COLOR);
}

//v1.01e7: the result without Close (wait 0): shown for a second, then the area under the box put back (the saves
//when Settings > Notification confirmation is off, as the old file messages did)
void scope_busy_done_wait(const char *result, uint32 color, uint32 wait)
{
  if(wait)
  {
    scope_busy_done(result, color);
    return;
  }

  if(!busy_open)
    return;

  busy_line(result, color);
  timer0_delay(1000);
  scope_busy_close();
}

//The result in the box, Close (red, as wide as its text); the area under the box put back after Close
void scope_busy_done(const char *result, uint32 color)
{
  int32 bw, bx, by;

  if(!busy_open)
    return;

  busy_line(result, color);
  display_set_font(&font_3);
  bw = (int32)scope_text_width("Close") + 40;
  bx = busy_x + ((busy_w - bw) / 2);
  by = busy_y + busy_h - 24 - BUSY_BH;
  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(bx, by, bw, BUSY_BH, 4);
  display_set_fg_color(WHITE_COLOR);
  display_text(bx + ((bw - (int32)scope_text_width("Close")) / 2), by + 11, "Close");

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(havetouch && ((int32)ytouch >= (by - 6)) && ((int32)ytouch < (by + BUSY_BH + 6)) && ((int32)xtouch >= (bx - 10)) &&
       ((int32)xtouch < (bx + bw + 10)))
      break;
  }

  tp_i2c_wait_for_touch_release();
  display_set_source_buffer(busy_buf ? busy_buf : displaybuffer2);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(busy_x, busy_y, busy_w + 1, busy_h + 1);
  busy_open = 0;
  busy_buf  = 0;
}

uint32 scope_ir_export(char *msg)
{
  DIR    dir;
  char   fn[32], *p;
  int32  len;
  uint32 n = 0, bad = 0;

  if(f_opendir(&dir, IR_FOLDER) != FR_OK)
  {
    i2c_str(msg, "No folder \\ir_remotes on the SD card", msg + 47);
    return(0);
  }

  f_mkdir(IRIO_EXPORT);

  //v1.01e5: the files counted first for the progress
  {
    uint32 total = 0;

    while(irio_next(&dir, fn))
      total++;

    f_closedir(&dir);
    f_opendir(&dir, IR_FOLDER);
    scope_busy_progress(0, total);

    while(irio_next(&dir, fn))
    {
      if(((len = irio_read(IR_FOLDER, fn)) >= 0) && irio_write(IRIO_EXPORT, fn, ir_file_buf, (uint32)len))
        n++;
      else
        bad++;

      scope_busy_progress(n + bad, total);
    }
  }

  f_closedir(&dir);

  p = scope_print_decimal(msg, (int32)n, 0, 0);
  p = i2c_str(p, (n == 1) ? " remote exported to \\ir_export" : " remotes exported to \\ir_export", msg + 47);

  if(bad)
    i2c_str(scope_print_decimal(i2c_str(p, ", failed ", msg + 47), (int32)bad, 0, 0), "", msg + 47);

  return(n);
}

//The conflict of a key: 0 Keep, 1 Replace, 2 All (a box in the middle of the screen)
static uint32 irio_conflict(const char *remote, uint32 code, const char *have, const char *imp)
{
  char   l1[80], l2[80], *p;
  int32  x = 120, y = 150, w = 560, h = 180, bw = 160, k;     //(bw: the width of a button)
  static const char *const bt[3] = { "Keep", "Replace", "All" };
  static const uint32 bc[3] = { 0x0040C040, 0x00C08020, 0x00A03030 };

  p = i2c_str(l1, "Import: ", l1 + 79);
  i2c_str(p, remote, l1 + 79);
  p = i2c_str(l2, "Key ", l2 + 79);
  p = i2ct_num(p, code, (code > 0xFF) ? 16 : 8, 0);
  p = i2c_str(p, ": \"", l2 + 79);
  p = i2c_str(p, have, l2 + 79);
  p = i2c_str(p, "\" here, \"", l2 + 79);
  p = i2c_str(p, imp, l2 + 79);
  i2c_str(p, "\" imported", l2 + 79);

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer3);     //v1.01e4: only its area put back after it
  display_copy_rect_from_screen(x, y, w + 1, h + 1);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(x, y, w, h);
  display_set_fg_color(ORANGE_COLOR);
  display_draw_rect(x, y, w, h);
  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(x + 16, y + 16, (int8 *)l1);
  display_text(x + 16, y + 44, (int8 *)l2);
  display_set_fg_color(LIGHTGREY1_COLOR);
  display_text(x + 16, y + 72, "Keep it, replace it, or replace all the rest");

  for(k = 0; k < 3; k++)
  {
    display_set_fg_color(bc[k]);
    display_fill_rounded_rect(x + 20 + (k * (bw + 20)), y + h - 56, bw, 40, 3);
    display_set_fg_color(WHITE_COLOR);
    display_text(x + 20 + (k * (bw + 20)) + ((bw - (int32)scope_text_width(bt[k])) / 2), y + h - 45, (int8 *)bt[k]);
  }

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch || ((int32)ytouch < (y + h - 56)) || ((int32)ytouch >= (y + h - 16)))
      continue;

    for(k = 0; k < 3; k++)
    {
      if(((int32)xtouch >= (x + 20 + (k * (bw + 20)))) && ((int32)xtouch < (x + 20 + (k * (bw + 20)) + bw)))
      {
        tp_i2c_wait_for_touch_release();
        display_set_source_buffer(displaybuffer3);
        display_set_screen_buffer((uint16 *)maindisplaybuffer);
        display_copy_rect_to_screen(x, y, w + 1, h + 1);
        return((uint32)k);
      }
    }
  }
}

//v1.01e2: before the import: the files waiting in \ir_import; 0xFFFFFFFF: the folder was not there (made now)
uint32 scope_ir_import_check(void)
{
  DIR    dir;
  char   fn[32];
  uint32 n = 0;

  if(f_opendir(&dir, IRIO_IMPORT) != FR_OK)
  {
    f_mkdir(IRIO_IMPORT);
    return(0xFFFFFFFF);
  }

  while(irio_next(&dir, fn))
    n++;

  f_closedir(&dir);
  return(n);
}

//v1.01e3: the message box rounded, as big as its texts need (centred texts, 24 px round them and the button), its
//frame in the colour of the button that opened it, the second line in c2 (green a result, red an error)
//v1.01e4: Close red as everywhere, as wide as its text; the screen under the box kept (displaybuffer3) and only that
//area put back when it closes (no redraw of the whole page)
void scope_msg_box_c(const char *l1, const char *l2, uint32 frame, uint32 c2)
{
  int32 tw1, tw2, w, h, x, y, bw, bh = 40;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_font(&font_3);
  bw  = (int32)scope_text_width("Close") + 40;
  tw1 = (int32)scope_text_width(l1);
  tw2 = l2[0] ? (int32)scope_text_width(l2) : 0;
  w   = ((tw1 > tw2) ? tw1 : tw2);
  if(w < bw) w = bw;
  w  += 48;
  h   = 24 + 18 + (l2[0] ? 28 : 0) + 20 + bh + 24;
  x   = 400 - (w / 2);
  y   = 240 - (h / 2);

  //The screen under the box
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(x, y, w + 1, h + 1);

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rounded_rect(x, y, w, h, 8);
  display_set_fg_color(frame);
  display_draw_rounded_rect(x, y, w, h, 8);
  display_draw_rounded_rect(x + 1, y + 1, w - 2, h - 2, 7);

  display_set_fg_color(WHITE_COLOR);
  display_text(x + ((w - tw1) / 2), y + 24, (int8 *)l1);

  if(l2[0])
  {
    display_set_fg_color(c2);
    display_text(x + ((w - tw2) / 2), y + 52, (int8 *)l2);
  }

  //display_set_fg_color(frame);
  display_set_fg_color(0x00A03030);     //v1.01e4: Close red
  display_fill_rounded_rect(x + ((w - bw) / 2), y + h - 24 - bh, bw, bh, 4);
  display_set_fg_color(WHITE_COLOR);
  display_text(x + ((w - (int32)scope_text_width("Close")) / 2), y + h - 24 - bh + 11, "Close");

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    //v1.01e4: a little more room round Close for the finger
    if(havetouch && ((int32)ytouch >= (y + h - 30 - bh)) && ((int32)ytouch < (y + h - 18)) && ((int32)xtouch >= (x + ((w - bw) / 2) - 10)) &&
       ((int32)xtouch < (x + ((w + bw) / 2) + 10)))
    {
      tp_i2c_wait_for_touch_release();

      display_set_source_buffer(displaybuffer3);
      display_set_screen_buffer((uint16 *)maindisplaybuffer);
      display_copy_rect_to_screen(x, y, w + 1, h + 1);
      return;
    }
  }
}

#if 0     //v1.01e3: scope_msg_box_c
//v1.01e2: a message with Close only (two lines) in the middle of the screen; the caller draws its page again
void scope_msg_box(const char *l1, const char *l2)
{
  int32 x = 140, y = 160, w = 520, h = 150;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(x, y, w, h);
  display_set_fg_color(ORANGE_COLOR);
  display_draw_rect(x, y, w, h);
  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(x + 20, y + 20, (int8 *)l1);
  display_text(x + 20, y + 48, (int8 *)l2);
  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(x + (w / 2) - 70, y + h - 54, 140, 40, 3);
  display_set_fg_color(WHITE_COLOR);
  display_text(x + (w / 2) - ((int32)scope_text_width("Close") / 2), y + h - 43, "Close");

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(havetouch && ((int32)ytouch >= (y + h - 54)) && ((int32)ytouch < (y + h - 14)) && ((int32)xtouch >= (x + (w / 2) - 70)) &&
       ((int32)xtouch < (x + (w / 2) + 70)))
    {
      tp_i2c_wait_for_touch_release();
      return;
    }
  }
}

#endif

uint32 scope_ir_import(char *msg)
{
  uint32  imp_total = 0, imp_count = 0;     //v1.01e5: the progress
  DIR     dir;
  char    fn[32], nfn[32], *p;
  int32   len;
  uint32  nrem = 0, nkeys = 0, nconf = 0, nbad = 0, all = 0, i, k, j;
  DECNAME t;

  if(f_opendir(&dir, IRIO_IMPORT) != FR_OK)
  {
    i2c_str(msg, "No folder \\ir_import on the SD card", msg + 47);
    return(0);
  }

  f_mkdir(IR_FOLDER);
  ir_files_load();

  //v1.01e5: the progress: the files counted first
  {
    uint32 total = 0;

    while(irio_next(&dir, fn))
      total++;

    f_closedir(&dir);
    f_opendir(&dir, IRIO_IMPORT);
    scope_busy_progress(0, total);
    imp_total = total;
  }

  while(irio_next(&dir, fn))
  {
    scope_busy_progress(++imp_count, imp_total);

    if((len = irio_read(IRIO_IMPORT, fn)) < 0)
    {
      nbad++;
      continue;
    }

    ir_parse_remote(ir_file_buf);
    irio_imp = irr_tmp;

    if(irio_imp.err[0])
    {
      nbad++;
      continue;
    }

    //The same remote (protocol and address) in \ir_remotes
    for(i = 0; i < irr_n; i++)
      if(!irr[i].err[0] && i2cd_streq(irr[i].proto, irio_imp.proto) && (irr[i].addr == irio_imp.addr))
        break;

    if(i == irr_n)
    {
      //A new remote: its file (another name when that one is taken by another remote)
      i2c_str(nfn, fn, nfn + 31);

      for(k = 0; k < irr_n; k++)
      {
        if(i2cd_streq(irr[k].file, nfn))
        {
          p = i2c_str(nfn, "i", nfn + 31);
          p = scope_print_decimal(p, (int32)(nrem + 1), 0, 0);
          i2c_str(p, fn, nfn + 31);
          k = 0xFFFF;
        }
      }

      //The file again (ir_parse_remote cut its lines)
      if(((len = irio_read(IRIO_IMPORT, fn)) >= 0) && irio_write(IR_FOLDER, nfn, ir_file_buf, (uint32)len))
      {
        nrem++;
        nkeys += irio_imp.nkeys;
      }
      else
        nbad++;

      continue;
    }

    //Its keys into the file of the remote that is there
    memset(&t, 0, sizeof(t));
    t.kind = DN_IR;
    i2c_str(t.key, "KEY", t.key + 7);
    i2c_str(i2c_str(t.path, IR_FOLDER "\\", t.path + 47), irr[i].file, t.path + 47);

    for(k = 0; k < irio_imp.nkeys; k++)
    {
      for(j = 0; (j < irr[i].nkeys) && (irr[i].kcode[j] != irio_imp.kcode[k]); j++);

      t.code = irio_imp.kcode[k];

      if(j == irr[i].nkeys)
      {
        if(dec_name_write(&t, irio_imp.kname[k], 0))
          nkeys++;

        continue;
      }

      //The same name: nothing to do
      for(len = 0; irr[i].kname[j][len] && (irr[i].kname[j][len] == irio_imp.kname[k][len]); len++);

      if(!irr[i].kname[j][len] && !irio_imp.kname[k][len])
        continue;

      nconf++;

      if(!all)
      {
        uint32 a = irio_conflict(irr[i].name, irio_imp.kcode[k], irr[i].kname[j], irio_imp.kname[k]);

        if(a == 0)
          continue;

        if(a == 2)
          all = 1;
      }

      dec_name_write(&t, irio_imp.kname[k], 0);
    }

    nrem++;
  }

  f_closedir(&dir);
  ir_files_load();

  //"3 remotes, 24 keys added, 2 conflicts"
  p = scope_print_decimal(msg, (int32)nrem, 0, 0);
  p = i2c_str(p, (nrem == 1) ? " remote, " : " remotes, ", msg + 47);
  p = scope_print_decimal(p, (int32)nkeys, 0, 0);
  p = i2c_str(p, (nkeys == 1) ? " key added, " : " keys added, ", msg + 47);
  p = scope_print_decimal(p, (int32)nconf, 0, 0);
  p = i2c_str(p, (nconf == 1) ? " conflict" : " conflicts", msg + 47);

  if(nbad)
  {
    p = i2c_str(p, ", ", msg + 47);
    p = scope_print_decimal(p, (int32)nbad, 0, 0);
    i2c_str(p, " bad", msg + 47);
  }

  return(nrem);
}

static uint32 i2ct_jump(uint32 e)
{
  int32 first, shown, max_first;

  if(scopesettings.long_mode || scope_roll_ui() || (disp_xpos_per_sample <= 0.0) || (e >= i2c_nev))
    return(0);

  shown = (int32)(725.0 / disp_xpos_per_sample);
  first = i2c_ev[e].i0 - (shown / 2);
  max_first = (int32)fpgasettings.totalsamples - shown;

  if(max_first < 0)     max_first = 0;
  if(first > max_first) first = max_first;
  if(first < 0)         first = 0;

  scopesettings.triggerhorizontalposition = (int32)(((int32)disp_trigger_index - first) * disp_xpos_per_sample);
  previous_trigger_point_position = scopesettings.triggerhorizontalposition;
  return(1);
}

//v1.01d1: the last first row (the Watch table or the events)
static int32 i2ct_maxtop(void)
{
  int32 n;

  //The rows of the List are ready (decoded, filtered): the capture taken into the Watch table (once)
  if(dec_watch_view)
    watch_accumulate();

  n = dec_watch_view ? (int32)dec_watch_n : (int32)i2c_nev;

  return((n > I2CT_ROWS) ? (n - I2CT_ROWS) : 0);
}

//v1.01d1: Live: one pass of the scope's capture without drawing the trace; 1 when a new capture came. RUN / WAIT /
//STOP of the top bar are drawn into the screen kept under the List (displaybuffer2), shown when it closes.
static uint32 i2ct_live_capture(void)
{
  uint32 seq = dec_capture_seq;
  uint8  ts  = touchstate;     //the capture waits while a touch state of the trace is set

  touchstate = 0;
  display_set_screen_buffer(displaybuffer2);
  dec_live_capture = 1;
  scope_acquire_trace_data();
  dec_live_capture = 0;
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  touchstate = ts;

  return(seq != dec_capture_seq);
}

void scope_i2c_list(void)
{
  int32  top = 0, maxtop, top0, y0, nt, moved;
  uint32 jumped = 0;
  uint32 live_run = scopesettings.runstate;     //v1.01d1

  tp_i2c_wait_for_touch_release();

  //The screen is kept to come back to
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer2);
  display_copy_rect_from_screen(0, 0, 800, 480);

  //v1.01b6: decoded, numbered and annotated in i2ct_prepare (as v1.01b1 .. b2 did here), then the filter
  //i2ct_filter = DEC_FILT_ALL;
  //v1.01b9: the filter stays until it is changed (only when it does not belong to the protocol it is reset)
  if(((i2ct_filter == DEC_FILT_TX) || (i2ct_filter == DEC_FILT_RX)) && (scope_dec_proto != DEC_UART))
    i2ct_filter = DEC_FILT_ALL;

  if((i2ct_filter == DEC_FILT_ADDR) && (scope_dec_proto != DEC_I2C))
    i2ct_filter = DEC_FILT_ALL;

  if((i2ct_filter == DEC_FILT_CANID) && (scope_dec_proto != DEC_CAN))     //v1.01c8
    i2ct_filter = DEC_FILT_ALL;

  if((i2ct_filter == DEC_FILT_DMXCH) && (scope_dec_proto != DEC_DMX))     //v1.01c9
    i2ct_filter = DEC_FILT_ALL;

  if((i2ct_filter == DEC_FILT_KEY) && (i2ct_filter_kproto != scope_dec_proto))     //v1.01e0: a key of another protocol
    i2ct_filter = DEC_FILT_ALL;

  dec_list_jumped = 0;
  i2ct_prepare(1);
  i2ct_filter_apply();

  maxtop = i2ct_maxtop();     //v1.01d1

  i2ct_mark      = -1;     //v1.01b4
  i2ct_mark2     = -1;     //v1.01b8
  i2ct_status[0] = 0;

  //v1.01d1: Live not held by the tap that opened the List
  dec_live_touch  = timer0_get_ticks() - DEC_LIVE_HOLD;
  dec_live_paused = 0;

  i2ct_draw(top);

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
    {
      //v1.01d1: Live: a new capture decoded and the List drawn again (held while a row is marked and 2 s after a drag)
      if(dec_live)
      {
        uint32 held = (i2ct_mark >= 0) || ((timer0_get_ticks() - dec_live_touch) < DEC_LIVE_HOLD);

        if(!held && scopesettings.runstate && !scopesettings.long_mode && !scopesettings.waveviewmode && i2ct_live_capture())
        {
          i2ct_prepare(0);
          i2ct_filter_apply();
          maxtop = i2ct_maxtop();
          if(top > maxtop) top = maxtop;
          dec_live_paused = 0;
          live_run = scopesettings.runstate;
          i2ct_draw(top);
        }
        else if((held != dec_live_paused) || (live_run != scopesettings.runstate))
        {
          dec_live_paused = (uint8)held;
          live_run = scopesettings.runstate;
          i2ct_live_button();
        }
      }

      continue;
    }

    //Close
    if((xtouch >= 718) && (ytouch <= 44))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    //v1.01d9: Edit name / Delete name of the marked row (the keyboard, the file of \chips); the buttons go away after it
    if(!dec_watch_view && (i2ct_mark >= 0) && (ytouch < 28) && (xtouch >= DN_EDIT_X) && (xtouch < (DN_DEL_X + DN_BTN_W)) &&
       dec_name_can((uint32)i2ct_mark))
    {
      uint32 del = (xtouch >= DN_DEL_X);

      tp_i2c_wait_for_touch_release();
      dec_name_edit((uint32)i2ct_mark, del);

      i2ct_mark  = -1;
      i2ct_mark2 = -1;
      i2ct_prepare(0);
      i2ct_filter_apply();
      maxtop = i2ct_maxtop();
      if(top > maxtop) top = maxtop;
      i2ct_draw(top);
      continue;
    }

    //v1.01a5: format of the addresses / of the data: HEX -> DEC -> BIN (v1.01a6: the buttons under Close)
    if((xtouch >= 718) && (ytouch >= 52) && (ytouch <= 150))     //v1.01b5: 54 / 104, 44 high
    {
      if(ytouch < 101)
      {
        //if(scope_dec_proto == DEC_I2C)     //v1.01b1
        //if((scope_dec_proto == DEC_I2C) || (scope_dec_proto == DEC_LIN))     //v1.01d6: + the LIN PID
        if((scope_dec_proto == DEC_I2C) || (scope_dec_proto == DEC_LIN) || (scope_dec_proto == DEC_IR))     //v1.01d8: + the IR address
          scope_i2c_fmt_addr = (scope_i2c_fmt_addr + 1) % 3;
      }
      else
        scope_i2c_fmt_data = (scope_i2c_fmt_data + 1) % 3;

      i2ct_draw(top);
      tp_i2c_wait_for_touch_release();
      continue;
    }

    //v1.01a7: the chip choice (v1.01b1: I2C only)
    if((xtouch >= 718) && (ytouch >= 151) && (ytouch < 199) && (scope_dec_proto == DEC_I2C))
    {
      i2c_chip_pick();
      i2ct_annotate();
      i2ct_draw(top);
      continue;
    }

#if 0     //v1.01d8: Proto and Remote from the files (below)
    //v1.01d7: IR: the protocol from a list (Auto, Off, NEC ...)
    if((xtouch >= 718) && (ytouch >= 151) && (ytouch < 199) && (scope_dec_proto == DEC_IR))
    {
      int32 c;

      i2ct_pbutton(I2CT_Y_CHIP, "Proto", ir_proto_names[scope_ir_proto % IR_CHOICES], IR_COLOR, 1);
      tp_i2c_wait_for_touch_release();
      c = dec_pick(240, 40, 320, IR_CHOICES, "IR protocol", IR_CHOICES, ir_choice_name, scope_ir_proto);

      if(c >= 0)
      {
        scope_ir_proto = (uint8)c;
        i2ct_prepare(0);
        i2ct_filter_apply();
        maxtop = i2ct_maxtop();
        if(top > maxtop) top = maxtop;
      }

      i2ct_draw(top);
      continue;
    }

#endif
    //v1.01e0: UART: the bytes -> the lines as ASCII -> the lines as HEX (the List only, not the Watch view)
    if((xtouch >= 718) && (ytouch >= 151) && (ytouch < 199) && (scope_dec_proto == DEC_UART) && !dec_watch_view)
    {
      scope_uart_view = (uint8)((scope_uart_view + 1) % 3);
      i2ct_pbutton(I2CT_Y_CHIP, "View", (scope_uart_view == 1) ? "ASCII" : (scope_uart_view == 2) ? "HEX" : "Bytes", 0x0060B0FF, 1);
      tp_i2c_wait_for_touch_release();
      i2ct_mark  = -1;
      i2ct_mark2 = -1;
      i2ct_prepare(0);
      i2ct_filter_apply();
      maxtop = i2ct_maxtop();
      if(top > maxtop) top = maxtop;
      i2ct_draw(top);
      continue;
    }

    //v1.01d8: IR: the one button opens the window of the protocol (left) and the remote (right)
    if((xtouch >= 718) && (ytouch >= 151) && (ytouch < 199) && (scope_dec_proto == DEC_IR))
    {
      i2ct_pbutton(I2CT_Y_CHIP, ir_proto_short(), ir_rem_short(), IR_COLOR, 1);
      tp_i2c_wait_for_touch_release();
      ir_pick_window();

      //The files were read again: decoded again
      i2ct_prepare(0);
      i2ct_filter_apply();
      maxtop = i2ct_maxtop();
      if(top > maxtop) top = maxtop;

      i2ct_draw(top);
      continue;
    }

    //v1.01c2: the chip of 1-Wire / SPI from a list (Auto / Off and the files of \ow_chips / \spi_chips)
    //if((xtouch >= 718) && (ytouch >= 152) && (ytouch <= 202) && ((scope_dec_proto == DEC_1WIRE) || (scope_dec_proto == DEC_SPI)))
    if((xtouch >= 718) && (ytouch >= 151) && (ytouch < 199) && (dec_xc_kind() < XC_KINDS))     //v1.01c8: + CAN
    {
      //uint32 kind = (scope_dec_proto == DEC_1WIRE) ? XC_OW : XC_SPI;
      uint32 kind = dec_xc_kind();
      int32  c;

      i2ct_pbutton(I2CT_Y_CHIP, "Chip", xc_choice_short(), 0x0040C040, 1);
      tp_i2c_wait_for_touch_release();

      //v1.01d7: LIN: the window with a tab per chip (AR6000 ...), Auto and Off in each
      if(kind == XC_LIN)
      {
        if(lin_chip_pick(I2CC2_X, I2CC2_Y, I2CC2_W, I2CC2_H))
        {
          i2ct_prepare(0);
          i2ct_filter_apply();
          maxtop = i2ct_maxtop();
          if(top > maxtop) top = maxtop;
        }

        i2ct_draw(top);
        continue;
      }

      //c = dec_pick(200, 40, 400, 9, (kind == XC_OW) ? "1-Wire chip" : "SPI chip", xc_n + xc_first(kind), xc_choice_name, *xc_choice(kind));
      //c = dec_pick(160, 40, 480, 9, (kind == XC_OW) ? "1-Wire chip" : "SPI chip", xc_n + xc_first(kind), xc_choice_name, *xc_choice(kind));     //v1.01c3: wider for NAME up to 56 characters
      //c = dec_pick(160, 40, 480, 9, (kind == XC_OW) ? "1-Wire chip" : (kind == XC_CAN) ? "CAN (IDs / chip)" : "SPI chip", xc_n + xc_first(kind), xc_choice_name, *xc_choice(kind));     //v1.01c8: + CAN
      //c = dec_pick(160, 40, 480, 9, (kind == XC_OW) ? "1-Wire chip" : (kind == XC_CAN) ? "CAN (IDs / chip)" : (kind == XC_DMX) ? "DMX fixture" : "SPI chip",
      //             xc_n + xc_first(kind), xc_choice_name, *xc_choice(kind));     //v1.01c9: + DMX
      c = dec_pick(160, 40, 480, 9, (kind == XC_OW) ? "1-Wire chip" : (kind == XC_CAN) ? "CAN (IDs / chip)" : (kind == XC_DMX) ? "DMX fixture" :
                   (kind == XC_LIN) ? "LIN chip / configuration" : "SPI chip", xc_n + xc_first(kind), xc_choice_name, *xc_choice(kind));     //v1.01d2: + LIN

      if(c >= 0)
      {
        *xc_choice(kind) = (uint8)c;
        xc_keep(kind);
        i2ct_prepare(0);
        i2ct_filter_apply();
        maxtop = i2ct_maxtop();     //v1.01d1
        if(top > maxtop) top = maxtop;
      }

      i2ct_draw(top);
      continue;
    }

    //v1.01b4: Next NACK / error: the row framed and brought into view (wraps round)
    //v1.01d1: in the Watch view the button empties the table (the next capture fills it again)
    if((xtouch >= 718) && (ytouch >= 199) && (ytouch < 248) && dec_watch_view)
    {
      i2ct_pbutton(I2CT_Y_NEXT, "Clear", "Watch", YELLOW_COLOR, 1);
      tp_i2c_wait_for_touch_release();
      watch_clear();
      dec_watch_seq = dec_capture_seq;
      top    = 0;
      maxtop = 0;
      i2ct_draw(top);
      continue;
    }

    if((xtouch >= 718) && (ytouch >= 199) && (ytouch < 248))
    {
      i2ct_pbutton(I2CT_Y_NEXT, "Next", (scope_dec_proto == DEC_I2C) ? "NACK" : "error", YELLOW_COLOR, 1);
      tp_i2c_wait_for_touch_release();

      nt = dec_next_error((i2ct_mark >= 0) ? i2ct_mark : (top - 1));
      i2ct_status[0] = 0;

      if(nt < 0)
        i2c_str(i2ct_status, (scope_dec_proto == DEC_I2C) ? "No NACK" : "No error", i2ct_status + 47);
      else
      {
        i2ct_mark = nt;
        i2ct_mark2 = -1;     //v1.01b8

        if((nt < top) || (nt >= (top + I2CT_ROWS)))
        {
          top = nt - 2;
          if(top > maxtop) top = maxtop;
          if(top < 0)      top = 0;
        }
      }

      i2ct_draw(top);
      continue;
    }

    //v1.01b6: the filter (a list to choose from), the rows made again
    //if((xtouch >= 718) && (ytouch >= 257) && (ytouch <= 308))
    if((xtouch >= 718) && (ytouch >= 248) && (ytouch < 297))     //v1.01d1: Live under it
    {
      char ft[24];

      i2ct_pbutton(I2CT_Y_FILT, "Filter", i2ct_filter_name(ft), 0x00C0C0C0, 1);
      tp_i2c_wait_for_touch_release();
      i2ct_filter_pick();

      //v1.01d1: the Watch table made again from the capture with the new filter
      if(dec_watch_view)
        watch_clear();

      i2ct_mark = -1;
      i2ct_mark2 = -1;     //v1.01b8
      top       = 0;
      maxtop    = i2ct_maxtop();     //v1.01d1
      i2ct_draw(top);
      continue;
    }

    //v1.01d1: Live on / off (on and held by a marked row: the marks go and Live goes on)
    if((xtouch >= 718) && (ytouch >= 297) && (ytouch < 338))
    {
      if(dec_live && (i2ct_mark >= 0))
      {
        i2ct_mark      = -1;
        i2ct_mark2     = -1;
        i2ct_status[0] = 0;
      }
      else
        dec_live ^= 1;

      dec_live_paused = 0;
      i2ct_draw(top);
      tp_i2c_wait_for_touch_release();
      continue;
    }

    //v1.01d1: the Watch view on / off
    if((xtouch >= 718) && (ytouch >= 338) && (ytouch < 379))
    {
      dec_watch_view ^= 1;
      i2ct_mark  = -1;
      i2ct_mark2 = -1;
      top        = 0;
      maxtop     = i2ct_maxtop();

      i2ct_draw(top);
      tp_i2c_wait_for_touch_release();
      continue;
    }

    //v1.01b4: Save / Load
    //v1.01d1: the Watch view has no Load
    if((xtouch >= 718) && (ytouch >= 379) && dec_watch_view && (ytouch >= 427))
    {
      tp_i2c_wait_for_touch_release();
      continue;
    }

    if((xtouch >= 718) && (ytouch >= 379))     //v1.01d9: Save 381, Load 430
    {
      if(ytouch < 427)
      {
        i2ct_pbutton(I2CT_Y_SAVE, "Save", dec_watch_view ? "Watch" : "List", 0x0060A0FF, 1);
        tp_i2c_wait_for_touch_release();
        //v1.01e6: the box at once (the screen under it in displaybuffer4: displaybuffer2 holds the screen under the
        //List), the result in it
        scope_busy_buffer(displaybuffer4);
        scope_busy_open(dec_watch_view ? "Save Watch" : "Save List", "Saving...", 0x0060A0FF);
        dec_list_save();
        //v1.01e7: Close only with Notification confirmation on
        scope_busy_done_wait(i2ct_status, (i2ct_status[0] == 'S') && (i2ct_status[1] == 'a') && (i2ct_status[4] == 'd') ? GREEN_COLOR : RED_COLOR,
                             scopesettings.confirmationmode);
      }
      else
      {
        i2ct_pbutton(I2CT_LAST_Y, "Load", "List", 0x0060D060, 1);     //v1.01d7
        tp_i2c_wait_for_touch_release();
        i2ct_status[0] = 0;
        dec_list_load();
      }

      i2ct_draw(top);
      continue;
    }

    //v1.01a6: nothing else in the right column
    if(xtouch >= 718)
    {
      tp_i2c_wait_for_touch_release();
      continue;
    }

    //Drag: the rows follow the finger
    y0   = ytouch;
    top0 = top;
    moved = 0;     //v1.01b6

    //v1.01d8: dragged left / right (more than up / down): the columns move, the cut texts can be read
    {
      int32 hx0 = xtouch, h0 = i2ct_hoff, nh, horiz = -1;

      while(havetouch)
      {
        int32 dx = (int32)xtouch - hx0, dy = (int32)ytouch - y0;

        if((dy > 8) || (dy < -8) || (dx > 8) || (dx < -8))
        {
          moved = 1;

          if(horiz < 0)
            horiz = (((dx < 0) ? -dx : dx) > ((dy < 0) ? -dy : dy)) ? 1 : 0;
        }

        if(horiz == 1)
        {
          nh = h0 - dx;

          if(nh < 0)         nh = 0;
          if(nh > i2ct_hmax) nh = i2ct_hmax;

          if(nh != i2ct_hoff)
          {
            i2ct_hoff = nh;
            i2ct_draw(top);
          }
        }
        else
        {
          nt = top0 + ((y0 - (int32)ytouch) / I2CT_ROW_H);

          if(nt < 0)      nt = 0;
          if(nt > maxtop) nt = maxtop;

          if(nt != top)
          {
            top = nt;
            i2ct_draw(top);
          }
        }

        tp_i2c_read_status();
      }
    }

    //v1.01d1: Live held 2 s after the finger left the List
    dec_live_touch = timer0_get_ticks();

    //v1.01d1: the rows of the Watch view are not marked
    if(dec_watch_view)
      continue;

    //v1.01b6: a tap on a row: the List closes and the trace shows that time in the middle
    //v1.01b8: the first tap marks the row (yellow), a tap on another row marks it too (light blue) and shows the time
    //between them; a tap on a marked row shows it on the trace (as the tap in v1.01b6)
    if(!moved && (y0 >= I2CT_Y0) && (y0 < (I2CT_Y0 + (I2CT_ROWS * I2CT_ROW_H))))
    {
      nt = top + ((y0 - I2CT_Y0) / I2CT_ROW_H);

      if(nt < (int32)i2c_nev)
      {
        if((nt == i2ct_mark) || (nt == i2ct_mark2))
        {
          if(i2ct_jump((uint32)nt))
          {
            jumped = 1;
            break;
          }
        }
        else if(i2ct_mark < 0)
        {
          i2ct_mark  = nt;
          i2ct_mark2 = -1;
          i2c_str(i2ct_status, "Tap a 2nd row: time", i2ct_status + 47);
        }
        else
        {
          char  tt[24], *pp;
          int32 d = i2c_ev[nt].i0 - i2c_ev[i2ct_mark].i0;

          i2ct_mark2 = nt;
          i2c_time_text(tt, (d < 0) ? -d : d);
          pp = i2c_str(i2ct_status, (d < 0) ? "dt = -" : "dt = ", i2ct_status + 47);
          i2c_str(pp, tt, i2ct_status + 47);
        }

        i2ct_draw(top);
      }
    }
  }

  display_set_source_buffer(displaybuffer2);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);

  //v1.01b6: the trace drawn again at the new place
  if(jumped)
  {
    dec_list_jumped = 1;
    scope_display_trace_data();
  }
}


//----------------------------------------------------------------------------------------------------------------------------------
//v1.01a3: the decoder's window, opened by a tap on the text "Decode I2C" in the channel menu: threshold Auto (50 % of
//each channel's swing) or Manual (SDA / SCL in V, - / + by 50 mV), address 7 / 10 bit, values HEX / DEC, List, Close.
//A touch outside the window closes it too. The screen under it is kept in displaybuffer3.
#define I2CW_X      180
#define I2CW_Y      70
#define I2CW_W      400
#define I2CW_H      350

static void i2cw_button(int32 x, int32 y, int32 w, const char *text, uint32 on, uint32 dim)
{
  display_set_fg_color(on ? ORANGE_COLOR : MIDLEGREY_COLOR);
  display_fill_rounded_rect(x, y, w, 34, 3);
  display_set_fg_color(dim ? LIGHTGREY1_COLOR : on ? BLACK_COLOR : WHITE_COLOR);
  display_set_font(&font_3);
  //display_text(x + 8, y + 9, (int8 *)text);
  //v1.01b2: centred in the button
  display_text(x + ((w - (int32)scope_text_width(text)) / 2), y + 9, (int8 *)text);
}

//v1.01b2: a button with its own fill and text colour
static void i2cw_cbutton(int32 x, int32 y, int32 w, const char *text, uint32 fill, uint32 color)
{
  display_set_fg_color(fill);
  display_fill_rounded_rect(x, y, w, 34, 3);
  display_set_fg_color(color);
  display_set_font(&font_3);
  display_text(x + ((w - (int32)scope_text_width(text)) / 2), y + 9, (int8 *)text);
}

static void i2cw_volts(char *buf, int32 mv)
{
  char *p = buf;

  if(mv < 0)
  {
    *p++ = '-';
    mv = -mv;
  }

  p = scope_print_decimal(p, mv / 1000, 0, 0);
  *p++ = '.';
  *p++ = '0' + ((mv / 100) % 10);
  *p++ = '0' + ((mv / 10) % 10);
  *p++ = ' ';
  *p++ = 'V';
  *p = 0;
}

#if 0     //v1.01b1: the I2C only window, replaced by the one for all protocols below
static void i2cw_draw(void)
{
  char   t[16];
  uint32 c, dim = scope_i2c_thr_auto;
  int32  y;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(I2CW_X, I2CW_Y, I2CW_W, I2CW_H);
  display_set_fg_color(ORANGE_COLOR);
  display_draw_rect(I2CW_X, I2CW_Y, I2CW_W, I2CW_H);

  display_set_font(&font_3);
  display_text(I2CW_X + 12, I2CW_Y + 10, "I2C decoder   SDA = CH1, SCL = CH2");

  display_set_fg_color(WHITE_COLOR);
  display_text(I2CW_X + 12, I2CW_Y + 54, "Threshold");
  i2cw_button(I2CW_X + 150, I2CW_Y + 46, 100, "Auto 50%", scope_i2c_thr_auto, 0);
  i2cw_button(I2CW_X + 270, I2CW_Y + 46, 100, "Manual", !scope_i2c_thr_auto, 0);

  for(c = 0; c < 2; c++)
  {
    y = I2CW_Y + 96 + (c * 46);
    display_set_font(&font_3);
    display_set_fg_color(dim ? LIGHTGREY1_COLOR : WHITE_COLOR);
    display_text(I2CW_X + 12, y + 8, c ? "SCL (CH2)" : "SDA (CH1)");
    i2cw_button(I2CW_X + 150, y, 44, " -", 0, dim);
    i2cw_volts(t, scope_i2c_thr_mv[c]);
    display_set_font(&font_3);
    display_set_fg_color(dim ? LIGHTGREY1_COLOR : WHITE_COLOR);
    display_text(I2CW_X + 206, y + 9, t);
    i2cw_button(I2CW_X + 326, y, 44, " +", 0, dim);
  }

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(I2CW_X + 12, I2CW_Y + 196, "Address");
  i2cw_button(I2CW_X + 150, I2CW_Y + 188, 100, "7 bit", !scope_i2c_addr10, 0);
  i2cw_button(I2CW_X + 270, I2CW_Y + 188, 100, "10 bit", scope_i2c_addr10, 0);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(I2CW_X + 12, I2CW_Y + 242, "Values");
  i2cw_button(I2CW_X + 150, I2CW_Y + 234, 100, "HEX", !scope_i2c_dec, 0);
  i2cw_button(I2CW_X + 270, I2CW_Y + 234, 100, "DEC", scope_i2c_dec, 0);

  i2cw_button(I2CW_X + 150, I2CW_Y + 296, 100, "List", 0, 0);
  i2cw_button(I2CW_X + 270, I2CW_Y + 296, 100, "Close", 0, 0);
}

static uint32 i2cw_in(int32 x, int32 y, int32 bx, int32 by, int32 bw)
{
  return((x >= (I2CW_X + bx)) && (x < (I2CW_X + bx + bw)) && (y >= (I2CW_Y + by)) && (y < (I2CW_Y + by + 34)));
}

void scope_i2c_settings_window(void)
{
  int32  x, y, c, list;

  tp_i2c_wait_for_touch_release();

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(I2CW_X, I2CW_Y, I2CW_W + 1, I2CW_H + 1);

  i2cw_draw();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    list = 0;

    //Outside: close
    if((x < I2CW_X) || (x > (I2CW_X + I2CW_W)) || (y < I2CW_Y) || (y > (I2CW_Y + I2CW_H)))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    if(i2cw_in(x, y, 150, 46, 100))       scope_i2c_thr_auto = 1;
    else if(i2cw_in(x, y, 270, 46, 100))  scope_i2c_thr_auto = 0;
    else if(i2cw_in(x, y, 150, 188, 100)) scope_i2c_addr10 = 0;
    else if(i2cw_in(x, y, 270, 188, 100)) scope_i2c_addr10 = 1;
    else if(i2cw_in(x, y, 150, 234, 100)) scope_i2c_dec = 0;
    else if(i2cw_in(x, y, 270, 234, 100)) scope_i2c_dec = 1;
    else if(i2cw_in(x, y, 150, 296, 100)) list = 1;
    else if(i2cw_in(x, y, 270, 296, 100))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }
    else if(!scope_i2c_thr_auto)
    {
      for(c = 0; c < 2; c++)
      {
        if(i2cw_in(x, y, 150, 96 + (c * 46), 44) && (scope_i2c_thr_mv[c] > -20000))
          scope_i2c_thr_mv[c] -= 50;
        else if(i2cw_in(x, y, 326, 96 + (c * 46), 44) && (scope_i2c_thr_mv[c] < 30000))
          scope_i2c_thr_mv[c] += 50;
      }
    }

    if(list)
    {
      scope_i2c_list();
      i2cw_draw();
      continue;
    }

    i2cw_draw();
    tp_i2c_wait_for_touch_release();
  }

  display_set_source_buffer(displaybuffer3);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(I2CW_X, I2CW_Y, I2CW_W + 1, I2CW_H + 1);
}

#endif

#if 0     //v1.01b2: the three protocol window, replaced by the five protocol one below
//v1.01b1: the window for all three protocols: Protocol I2C / UART / SPI on top, the thresholds (CH1 / CH2 named by
//the protocol), then two rows of the protocol: I2C address 7 / 10 bit and values HEX / DEC; UART baud rate (- / +) and
//data bits, parity, stop bits, idle level; SPI mode 0..3, MSB / LSB first, 8 / 16 bit words. List and Close.
#undef  I2CW_Y
#undef  I2CW_H
#define I2CW_Y      40
#define I2CW_H      400

static void i2cw_draw(void)
{
  static const char *const chname[3][2] = { { "SDA (CH1)", "SCL (CH2)" }, { "TX (CH1)", "RX (CH2)" }, { "SCLK (CH1)", "Data (CH2)" } };
  static const char *const parname[3] = { "None", "Even", "Odd" };
  char   t[16];
  uint32 c, dim = scope_i2c_thr_auto, pr = scope_dec_proto % 3;
  int32  y;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(I2CW_X, I2CW_Y, I2CW_W, I2CW_H);
  display_set_fg_color(ORANGE_COLOR);
  display_draw_rect(I2CW_X, I2CW_Y, I2CW_W, I2CW_H);

  display_set_font(&font_3);
  display_text(I2CW_X + 12, I2CW_Y + 10, "Decoder");

  display_set_fg_color(WHITE_COLOR);
  display_text(I2CW_X + 12, I2CW_Y + 52, "Protocol");
  i2cw_button(I2CW_X + 150, I2CW_Y + 44, 74, "I2C",  pr == DEC_I2C, 0);
  i2cw_button(I2CW_X + 232, I2CW_Y + 44, 74, "UART", pr == DEC_UART, 0);
  i2cw_button(I2CW_X + 314, I2CW_Y + 44, 74, "SPI",  pr == DEC_SPI, 0);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(I2CW_X + 12, I2CW_Y + 96, "Threshold");
  i2cw_button(I2CW_X + 150, I2CW_Y + 88, 100, "Auto 50%", scope_i2c_thr_auto, 0);
  i2cw_button(I2CW_X + 270, I2CW_Y + 88, 100, "Manual", !scope_i2c_thr_auto, 0);

  for(c = 0; c < 2; c++)
  {
    y = I2CW_Y + 132 + (c * 44);
    display_set_font(&font_3);
    display_set_fg_color(dim ? LIGHTGREY1_COLOR : WHITE_COLOR);
    display_text(I2CW_X + 12, y + 8, (int8 *)chname[pr][c]);
    i2cw_button(I2CW_X + 150, y, 44, " -", 0, dim);
    i2cw_volts(t, scope_i2c_thr_mv[c]);
    display_set_font(&font_3);
    display_set_fg_color(dim ? LIGHTGREY1_COLOR : WHITE_COLOR);
    display_text(I2CW_X + 206, y + 9, t);
    i2cw_button(I2CW_X + 326, y, 44, " +", 0, dim);
  }

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);

  if(pr == DEC_UART)
  {
    display_text(I2CW_X + 12, I2CW_Y + 230, "Baud rate");
    i2cw_button(I2CW_X + 150, I2CW_Y + 222, 44, " -", 0, 0);
    scope_print_decimal(t, uart_bauds[scope_uart_baud % UART_BAUDS], 0, 0);
    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(I2CW_X + 206, I2CW_Y + 231, t);
    i2cw_button(I2CW_X + 326, I2CW_Y + 222, 44, " +", 0, 0);

    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(I2CW_X + 12, I2CW_Y + 276, "Format");
    i2cw_button(I2CW_X + 150, I2CW_Y + 268, 58, scope_uart_7bit ? "7 bit" : "8 bit", 1, 0);
    i2cw_button(I2CW_X + 212, I2CW_Y + 268, 58, parname[scope_uart_parity % 3], scope_uart_parity != 0, 0);
    i2cw_button(I2CW_X + 274, I2CW_Y + 268, 58, scope_uart_stop2 ? "2 stp" : "1 stp", 1, 0);
    i2cw_button(I2CW_X + 336, I2CW_Y + 268, 58, scope_uart_inv ? "Inv" : "Norm", scope_uart_inv, 0);
  }
  else if(pr == DEC_SPI)
  {
    display_text(I2CW_X + 12, I2CW_Y + 230, "Mode");

    for(c = 0; c < 4; c++)
    {
      t[0] = '0' + c;
      t[1] = 0;
      i2cw_button(I2CW_X + 150 + (c * 62), I2CW_Y + 222, 58, t, scope_spi_mode == c, 0);
    }

    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(I2CW_X + 12, I2CW_Y + 276, "Bits");
    i2cw_button(I2CW_X + 150, I2CW_Y + 268, 58, "MSB", !scope_spi_lsb, 0);
    i2cw_button(I2CW_X + 212, I2CW_Y + 268, 58, "LSB", scope_spi_lsb, 0);
    i2cw_button(I2CW_X + 274, I2CW_Y + 268, 58, "8 bit", !scope_spi_16, 0);
    i2cw_button(I2CW_X + 336, I2CW_Y + 268, 58, "16bit", scope_spi_16, 0);
  }
  else
  {
    display_text(I2CW_X + 12, I2CW_Y + 230, "Address");
    i2cw_button(I2CW_X + 150, I2CW_Y + 222, 100, "7 bit", !scope_i2c_addr10, 0);
    i2cw_button(I2CW_X + 270, I2CW_Y + 222, 100, "10 bit", scope_i2c_addr10, 0);

    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(I2CW_X + 12, I2CW_Y + 276, "Values");
    i2cw_button(I2CW_X + 150, I2CW_Y + 268, 100, "HEX", !scope_i2c_dec, 0);
    i2cw_button(I2CW_X + 270, I2CW_Y + 268, 100, "DEC", scope_i2c_dec, 0);
  }

  i2cw_button(I2CW_X + 150, I2CW_Y + 340, 100, "List", 0, 0);
  i2cw_button(I2CW_X + 270, I2CW_Y + 340, 100, "Close", 0, 0);
}

static uint32 i2cw_in(int32 x, int32 y, int32 bx, int32 by, int32 bw)
{
  return((x >= (I2CW_X + bx)) && (x < (I2CW_X + bx + bw)) && (y >= (I2CW_Y + by)) && (y < (I2CW_Y + by + 34)));
}

void scope_i2c_settings_window(void)
{
  int32  x, y, c, list;

  tp_i2c_wait_for_touch_release();

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(I2CW_X, I2CW_Y, I2CW_W + 1, I2CW_H + 1);

  i2cw_draw();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    list = 0;

    //Outside: close
    if((x < I2CW_X) || (x > (I2CW_X + I2CW_W)) || (y < I2CW_Y) || (y > (I2CW_Y + I2CW_H)))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    if(i2cw_in(x, y, 150, 44, 74))        scope_dec_proto = DEC_I2C;
    else if(i2cw_in(x, y, 232, 44, 74))   scope_dec_proto = DEC_UART;
    else if(i2cw_in(x, y, 314, 44, 74))   scope_dec_proto = DEC_SPI;
    else if(i2cw_in(x, y, 150, 88, 100))  scope_i2c_thr_auto = 1;
    else if(i2cw_in(x, y, 270, 88, 100))  scope_i2c_thr_auto = 0;
    else if(i2cw_in(x, y, 150, 340, 100)) list = 1;
    else if(i2cw_in(x, y, 270, 340, 100))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }
    else if((y >= (I2CW_Y + 132)) && (y < (I2CW_Y + 210)))
    {
      if(!scope_i2c_thr_auto)
      {
        for(c = 0; c < 2; c++)
        {
          if(i2cw_in(x, y, 150, 132 + (c * 44), 44) && (scope_i2c_thr_mv[c] > -20000))
            scope_i2c_thr_mv[c] -= 50;
          else if(i2cw_in(x, y, 326, 132 + (c * 44), 44) && (scope_i2c_thr_mv[c] < 30000))
            scope_i2c_thr_mv[c] += 50;
        }
      }
    }
    else if(scope_dec_proto == DEC_UART)
    {
      if(i2cw_in(x, y, 150, 222, 44) && (scope_uart_baud > 0))                     scope_uart_baud--;
      else if(i2cw_in(x, y, 326, 222, 44) && (scope_uart_baud < (UART_BAUDS - 1)))  scope_uart_baud++;
      else if(i2cw_in(x, y, 150, 268, 58)) scope_uart_7bit ^= 1;
      else if(i2cw_in(x, y, 212, 268, 58)) scope_uart_parity = (scope_uart_parity + 1) % 3;
      else if(i2cw_in(x, y, 274, 268, 58)) scope_uart_stop2 ^= 1;
      else if(i2cw_in(x, y, 336, 268, 58)) scope_uart_inv ^= 1;
    }
    else if(scope_dec_proto == DEC_SPI)
    {
      for(c = 0; c < 4; c++)
        if(i2cw_in(x, y, 150 + (c * 62), 222, 58))
          scope_spi_mode = (uint8)c;

      if(i2cw_in(x, y, 150, 268, 58))      scope_spi_lsb = 0;
      else if(i2cw_in(x, y, 212, 268, 58)) scope_spi_lsb = 1;
      else if(i2cw_in(x, y, 274, 268, 58)) scope_spi_16 = 0;
      else if(i2cw_in(x, y, 336, 268, 58)) scope_spi_16 = 1;
    }
    else
    {
      if(i2cw_in(x, y, 150, 222, 100))      scope_i2c_addr10 = 0;
      else if(i2cw_in(x, y, 270, 222, 100)) scope_i2c_addr10 = 1;
      else if(i2cw_in(x, y, 150, 268, 100)) scope_i2c_dec = 0;
      else if(i2cw_in(x, y, 270, 268, 100)) scope_i2c_dec = 1;
    }

    if(list)
    {
      scope_i2c_list();
      i2cw_draw();
      continue;
    }

    i2cw_draw();
    tp_i2c_wait_for_touch_release();
  }

  display_set_source_buffer(displaybuffer3);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(I2CW_X, I2CW_Y, I2CW_W + 1, I2CW_H + 1);
}

#endif

//v1.01b2: the window for all five protocols, 480 wide: On / Off at the top, Protocol I2C / UART / SPI / 1-Wire / LIN
//(the chosen one in its own colour) with Swap (the roles of CH1 / CH2: SDA / SCL, TX / RX, SCLK / data, the line on
//CH2), the thresholds, two rows of the protocol, List (blue) and Close (red). Texts centred in the buttons.
#undef  I2CW_X
#undef  I2CW_Y
#undef  I2CW_W
#undef  I2CW_H
#define I2CW_X      160
//#define I2CW_Y      30
#define I2CW_Y      20      //v1.01d2: 8 protocols: the column ends at 361, List / Close lower
#define I2CW_W      480
//#define I2CW_H      420
#define I2CW_H      452

//static const uint32 dec_colors[DEC_PROTOS] = { ORANGE_COLOR, 0x0060B0FF, 0x0040C040, 0x00C080FF, 0x0000C0C0 };
//static const uint32 dec_colors[DEC_PROTOS] = { ORANGE_COLOR, 0x0060B0FF, 0x0040C040, 0x00C080FF, 0x0000C0C0, 0x00E0D040 };     //v1.01c3: CAN yellow
//static const uint32 dec_colors[DEC_PROTOS] = { ORANGE_COLOR, 0x0060B0FF, 0x0040C040, 0x00C080FF, 0x0000C0C0, 0x00E0D040, 0x00FF70B0 };     //v1.01c9: DMX pink
//static const uint32 dec_colors[DEC_PROTOS] = { ORANGE_COLOR, 0x0060B0FF, 0x0040C040, 0x00C080FF, 0x0000C0C0, 0x00E0D040, 0x00FF70B0, WS_COLOR };     //v1.01d2: WS2812
static const uint32 dec_colors[DEC_PROTOS] = { ORANGE_COLOR, 0x0060B0FF, 0x0040C040, 0x00C080FF, 0x0000C0C0, 0x00E0D040, 0x00FF70B0, WS_COLOR, IR_COLOR };     //v1.01d7: IR

#if 0     //v1.01b3: the v1.01b2 layout (protocols in a row, - / +), replaced by the one below
static void i2cw_draw(void)
{
  static const char *const chname[DEC_PROTOS][2] =
  {
    { "SDA", "SCL" }, { "TX", "RX" }, { "SCLK", "Data" }, { "Line", "-" }, { "Line", "-" },
    { "Line", "-" },    //v1.01c3: CAN
    { "Line", "-" },    //v1.01c9: DMX
    { "DIN", "-" }      //v1.01d2: WS2812
  };
  static const char *const parname[3] = { "None", "Even", "Odd" };
  char   t[24], *q;
  uint32 c, dim = scope_i2c_thr_auto, pr = scope_dec_proto % DEC_PROTOS, role;
  int32  y;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(I2CW_X, I2CW_Y, I2CW_W, I2CW_H);
  display_set_fg_color(dec_colors[pr]);
  display_draw_rect(I2CW_X, I2CW_Y, I2CW_W, I2CW_H);

  display_set_font(&font_3);
  display_text(I2CW_X + 12, I2CW_Y + 14, "Decoder");
  i2cw_cbutton(I2CW_X + I2CW_W - 100, I2CW_Y + 6, 90, scope_i2c_enabled ? "ON" : "OFF", scope_i2c_enabled ? GREEN_COLOR : MIDLEGREY_COLOR,
               scope_i2c_enabled ? BLACK_COLOR : WHITE_COLOR);

  //Protocols, each in its own colour when chosen
  for(c = 0; c < DEC_PROTOS; c++)
    i2cw_cbutton(I2CW_X + 12 + (c * 76), I2CW_Y + 50, 72, dec_names[c], (c == pr) ? dec_colors[c] : MIDLEGREY_COLOR, (c == pr) ? BLACK_COLOR : WHITE_COLOR);

  i2cw_cbutton(I2CW_X + 396, I2CW_Y + 50, 72, "Swap", scope_dec_swap ? YELLOW_COLOR : MIDLEGREY_COLOR, scope_dec_swap ? BLACK_COLOR : WHITE_COLOR);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(I2CW_X + 12, I2CW_Y + 104, "Threshold");
  i2cw_button(I2CW_X + 160, I2CW_Y + 96, 120, "Auto 50%", scope_i2c_thr_auto, 0);
  i2cw_button(I2CW_X + 300, I2CW_Y + 96, 120, "Manual", !scope_i2c_thr_auto, 0);

  for(c = 0; c < 2; c++)
  {
    //The channel and its role (Swap)
    role = c ^ scope_dec_swap;
    y = I2CW_Y + 140 + (c * 44);
    q = i2c_str(t, c ? "CH2 " : "CH1 ", t + 23);
    i2c_str(q, chname[pr][role], t + 23);
    display_set_font(&font_3);
    display_set_fg_color(dim ? LIGHTGREY1_COLOR : WHITE_COLOR);
    display_text(I2CW_X + 12, y + 8, (int8 *)t);
    i2cw_button(I2CW_X + 160, y, 44, "-", 0, dim);
    i2cw_volts(t, scope_i2c_thr_mv[c]);
    display_set_font(&font_3);
    display_set_fg_color(dim ? LIGHTGREY1_COLOR : WHITE_COLOR);
    display_text(I2CW_X + 290 - ((int32)scope_text_width(t) / 2), y + 9, t);
    i2cw_button(I2CW_X + 376, y, 44, "+", 0, dim);
  }

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);

  if((pr == DEC_UART) || (pr == DEC_LIN))
  {
    display_text(I2CW_X + 12, I2CW_Y + 240, "Baud rate");
    i2cw_button(I2CW_X + 160, I2CW_Y + 232, 44, "-", 0, 0);
    scope_print_decimal(t, (pr == DEC_LIN) ? lin_bauds[scope_lin_baud % LIN_BAUDS] : uart_bauds[scope_uart_baud % UART_BAUDS], 0, 0);
    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(I2CW_X + 290 - ((int32)scope_text_width(t) / 2), I2CW_Y + 241, t);
    i2cw_button(I2CW_X + 376, I2CW_Y + 232, 44, "+", 0, 0);
  }

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);

  if(pr == DEC_UART)
  {
    display_text(I2CW_X + 12, I2CW_Y + 286, "Format");
    i2cw_button(I2CW_X + 160, I2CW_Y + 278, 62, scope_uart_7bit ? "7 bit" : "8 bit", 1, 0);
    i2cw_button(I2CW_X + 226, I2CW_Y + 278, 62, parname[scope_uart_parity % 3], scope_uart_parity != 0, 0);
    i2cw_button(I2CW_X + 292, I2CW_Y + 278, 62, scope_uart_stop2 ? "2 stop" : "1 stop", 1, 0);
    i2cw_button(I2CW_X + 358, I2CW_Y + 278, 62, scope_uart_inv ? "Inv" : "Norm", scope_uart_inv, 0);
  }
  else if(pr == DEC_LIN)
  {
    display_text(I2CW_X + 12, I2CW_Y + 286, "Values");
    i2cw_button(I2CW_X + 160, I2CW_Y + 278, 120, "HEX", !scope_i2c_dec, 0);
    i2cw_button(I2CW_X + 300, I2CW_Y + 278, 120, "DEC", scope_i2c_dec, 0);
  }
  else if(pr == DEC_SPI)
  {
    display_text(I2CW_X + 12, I2CW_Y + 240, "Mode");

    for(c = 0; c < 4; c++)
    {
      t[0] = '0' + c;
      t[1] = 0;
      i2cw_button(I2CW_X + 160 + (c * 66), I2CW_Y + 232, 62, t, scope_spi_mode == c, 0);
    }

    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(I2CW_X + 12, I2CW_Y + 286, "Bits");
    i2cw_button(I2CW_X + 160, I2CW_Y + 278, 62, "MSB", !scope_spi_lsb, 0);
    i2cw_button(I2CW_X + 226, I2CW_Y + 278, 62, "LSB", scope_spi_lsb, 0);
    i2cw_button(I2CW_X + 292, I2CW_Y + 278, 62, "8 bit", !scope_spi_16, 0);
    i2cw_button(I2CW_X + 358, I2CW_Y + 278, 62, "16 bit", scope_spi_16, 0);
  }
  else if(pr == DEC_1WIRE)
  {
    display_text(I2CW_X + 12, I2CW_Y + 240, "Speed");
    i2cw_button(I2CW_X + 160, I2CW_Y + 232, 120, "Standard", !scope_ow_overdrive, 0);
    i2cw_button(I2CW_X + 300, I2CW_Y + 232, 120, "Overdrive", scope_ow_overdrive, 0);

    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(I2CW_X + 12, I2CW_Y + 286, "Values");
    i2cw_button(I2CW_X + 160, I2CW_Y + 278, 120, "HEX", !scope_i2c_dec, 0);
    i2cw_button(I2CW_X + 300, I2CW_Y + 278, 120, "DEC", scope_i2c_dec, 0);
  }
  else
  {
    display_text(I2CW_X + 12, I2CW_Y + 240, "Address");
    i2cw_button(I2CW_X + 160, I2CW_Y + 232, 120, "7 bit", !scope_i2c_addr10, 0);
    i2cw_button(I2CW_X + 300, I2CW_Y + 232, 120, "10 bit", scope_i2c_addr10, 0);

    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(I2CW_X + 12, I2CW_Y + 286, "Values");
    i2cw_button(I2CW_X + 160, I2CW_Y + 278, 120, "HEX", !scope_i2c_dec, 0);
    i2cw_button(I2CW_X + 300, I2CW_Y + 278, 120, "DEC", scope_i2c_dec, 0);
  }

  //List and Close set apart: List blue, Close red
  display_set_fg_color(0x00505050);
  display_draw_horz_line(I2CW_Y + 330, I2CW_X + 8, I2CW_X + I2CW_W - 8);
  i2cw_cbutton(I2CW_X + 160, I2CW_Y + 350, 120, "List", 0x002070D0, WHITE_COLOR);
  i2cw_cbutton(I2CW_X + 300, I2CW_Y + 350, 120, "Close", 0x00A03030, WHITE_COLOR);
}

static uint32 i2cw_in(int32 x, int32 y, int32 bx, int32 by, int32 bw)
{
  return((x >= (I2CW_X + bx)) && (x < (I2CW_X + bx + bw)) && (y >= (I2CW_Y + by)) && (y < (I2CW_Y + by + 34)));
}

void scope_i2c_settings_window(void)
{
  int32  x, y, c, list;

  tp_i2c_wait_for_touch_release();

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(I2CW_X, I2CW_Y, I2CW_W + 1, I2CW_H + 1);

  i2cw_draw();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    list = 0;

    //Outside: close
    if((x < I2CW_X) || (x > (I2CW_X + I2CW_W)) || (y < I2CW_Y) || (y > (I2CW_Y + I2CW_H)))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    if(i2cw_in(x, y, I2CW_W - 100, 6, 90))
      scope_i2c_enabled ^= 1;
    else if((y >= (I2CW_Y + 50)) && (y < (I2CW_Y + 84)) && (x >= (I2CW_X + 12)) && (x < (I2CW_X + 12 + (DEC_PROTOS * 76))))
      scope_dec_proto = (uint8)((x - (I2CW_X + 12)) / 76);
    else if(i2cw_in(x, y, 396, 50, 72))   scope_dec_swap ^= 1;
    else if(i2cw_in(x, y, 160, 96, 120))  scope_i2c_thr_auto = 1;
    else if(i2cw_in(x, y, 300, 96, 120))  scope_i2c_thr_auto = 0;
    else if(i2cw_in(x, y, 160, 350, 120)) list = 1;
    else if(i2cw_in(x, y, 300, 350, 120))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }
    else if((y >= (I2CW_Y + 140)) && (y < (I2CW_Y + 218)))
    {
      if(!scope_i2c_thr_auto)
      {
        for(c = 0; c < 2; c++)
        {
          if(i2cw_in(x, y, 160, 140 + (c * 44), 44) && (scope_i2c_thr_mv[c] > -20000))
            scope_i2c_thr_mv[c] -= 50;
          else if(i2cw_in(x, y, 376, 140 + (c * 44), 44) && (scope_i2c_thr_mv[c] < 30000))
            scope_i2c_thr_mv[c] += 50;
        }
      }
    }
    else if(scope_dec_proto == DEC_UART)
    {
      if(i2cw_in(x, y, 160, 232, 44) && (scope_uart_baud > 0))                     scope_uart_baud--;
      else if(i2cw_in(x, y, 376, 232, 44) && (scope_uart_baud < (UART_BAUDS - 1)))  scope_uart_baud++;
      else if(i2cw_in(x, y, 160, 278, 62)) scope_uart_7bit ^= 1;
      else if(i2cw_in(x, y, 226, 278, 62)) scope_uart_parity = (scope_uart_parity + 1) % 3;
      else if(i2cw_in(x, y, 292, 278, 62)) scope_uart_stop2 ^= 1;
      else if(i2cw_in(x, y, 358, 278, 62)) scope_uart_inv ^= 1;
    }
    else if(scope_dec_proto == DEC_LIN)
    {
      if(i2cw_in(x, y, 160, 232, 44) && (scope_lin_baud > 0))                    scope_lin_baud--;
      else if(i2cw_in(x, y, 376, 232, 44) && (scope_lin_baud < (LIN_BAUDS - 1)))  scope_lin_baud++;
      else if(i2cw_in(x, y, 160, 278, 120)) scope_i2c_dec = 0;
      else if(i2cw_in(x, y, 300, 278, 120)) scope_i2c_dec = 1;
    }
    else if(scope_dec_proto == DEC_SPI)
    {
      for(c = 0; c < 4; c++)
        if(i2cw_in(x, y, 160 + (c * 66), 232, 62))
          scope_spi_mode = (uint8)c;

      if(i2cw_in(x, y, 160, 278, 62))      scope_spi_lsb = 0;
      else if(i2cw_in(x, y, 226, 278, 62)) scope_spi_lsb = 1;
      else if(i2cw_in(x, y, 292, 278, 62)) scope_spi_16 = 0;
      else if(i2cw_in(x, y, 358, 278, 62)) scope_spi_16 = 1;
    }
    else if(scope_dec_proto == DEC_1WIRE)
    {
      if(i2cw_in(x, y, 160, 232, 120))      scope_ow_overdrive = 0;
      else if(i2cw_in(x, y, 300, 232, 120)) scope_ow_overdrive = 1;
      else if(i2cw_in(x, y, 160, 278, 120)) scope_i2c_dec = 0;
      else if(i2cw_in(x, y, 300, 278, 120)) scope_i2c_dec = 1;
    }
    else
    {
      if(i2cw_in(x, y, 160, 232, 120))      scope_i2c_addr10 = 0;
      else if(i2cw_in(x, y, 300, 232, 120)) scope_i2c_addr10 = 1;
      else if(i2cw_in(x, y, 160, 278, 120)) scope_i2c_dec = 0;
      else if(i2cw_in(x, y, 300, 278, 120)) scope_i2c_dec = 1;
    }

    if(list)
    {
      scope_i2c_list();
      i2cw_draw();
      continue;
    }

    i2cw_draw();
    tp_i2c_wait_for_touch_release();
  }

  display_set_source_buffer(displaybuffer3);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(I2CW_X, I2CW_Y, I2CW_W + 1, I2CW_H + 1);
}
#endif

//v1.01b3: the window laid out again: the protocols in a column on the right under ON / OFF, Swap left of ON / OFF,
//the labels nearer to their buttons, < and > (the arrows of the old clock panel) instead of - and +, HEX / DEC for UART
//and SPI too (third row), List and Close lower
#define DECW_LX       12      //labels
#define DECW_BX       100     //buttons from here ...
#define DECW_BE       360     //... to here
//#define DECW_PX       380     //the protocol column (and ON / OFF)
//#define DECW_PW       90
#define DECW_PX       379     //v1.01d7: the protocol column (and ON / OFF), in its frame from 372 to 473 (6 px round the
#define DECW_PW       88      //buttons, 5 px to the window's edge as on the left)
#define DECW_SWX      270     //Swap
//#define DECW_THR_Y    50
//#define DECW_CH_Y     96      //CH1, CH2 at +44
//#define DECW_A_Y      188
//#define DECW_B_Y      234
//#define DECW_C_Y      280
//v1.01b4: the top row set apart by a line (y 46), the rows 6 lower
#define DECW_TOP_LINE 46
//#define DECW_THR_Y    56
//#define DECW_CH_Y     100     //CH1, CH2 at +44
//#define DECW_A_Y      192
//#define DECW_B_Y      238
//#define DECW_C_Y      284
//#define DECW_LINE_Y   330
//#define DECW_LIST_Y   368
//#define DECW_LINE_Y   368     //v1.01d2: under the protocol frame (8 protocols, frame to 361)
//#define DECW_LIST_Y   408
//#define DECW_LIST_X   110
//#define DECW_CLOSE_X  250
//v1.01d7: the rows in rounded frames with a small title on the edge (as the bands of the List): Input (threshold and
//channels) y 50..187, Setup (the rows of the protocol) 196..338, Probes (the connections) 346..403 on the left
//(x 6..366), Protocol (the column) 50..404 on the right (x 372..473); List and Close under the left frames, so the
//protocol column can grow down (a 10th protocol fits)
#define DECW_THR_Y    60
#define DECW_CH_Y     104     //CH1, CH2 at +44
#define DECW_A_Y      206
#define DECW_B_Y      252
#define DECW_C_Y      298
#define DECW_LINE_Y   346     //the top edge of the Probes frame
#define DECW_LIST_Y   412
#define DECW_LIST_X   6
#define DECW_CLOSE_X  190
#define DECW_LC_W     176     //v1.01d7: List / Close as wide as half the left frames
#define DECW_GL_X     6       //the left frames
#define DECW_GL_W     361
#define DECW_IN_Y     50
#define DECW_IN_H     139
#define DECW_SET_Y    196
#define DECW_SET_H    143
#define DECW_PRB_H    59
#define DECW_GP_X     (DECW_PX - 7)
#define DECW_GP_W     (DECW_PW + 14)
#define DECW_FR_FILL  0x00182028     //as I2CT_BAND_FILL / I2CT_EDGE of the List
#define DECW_FR_EDGE  0x00505860
#define DECW_FR_TITLE 0x0090A0B0
#define DECW_HALF     125     //two buttons in a row: DECW_BX and DECW_BE - DECW_HALF
#define DECW_Q        62      //four buttons in a row, 66 apart
#define DECW_0X_X     (DECW_BX + 198)     //v1.01c3: the 0x switch of the Values row (fourth place)
//v1.01c6: the place (0..3, 66 apart) of HEX, DEC, BIN in the Values row; place 1 is the 0x button
static const uint8 decw_fmt_place[3] = { 0, 2, 3 };
#define DECW_SPLIT_W  64     //v1.01c7: each half of the "HEX | 0x" button (128 wide, DEC from + 132)
#define DECW_CANLINE_X (DECW_SWX - 100)
#define DECW_LIVE_X   DECW_BX     //v1.01d1: Live (62 wide, CANLINE_X from 170)     //v1.01c8: the CAN line button (RX/TX or CAN_H) left of Swap

#if 0     //v1.01c7: PINS in a fixed format and up to two lines, decw_pins_lines below
//v1.01c6: the line of the probe connections in the decoder window: "SHORT: PINS" of the chosen chip of the protocol,
//else (Auto, Off, no PINS in its file) the roles of the channels; with Swap CH1 and CH2 exchanged. The chips are read
//from the SD card here only when they are not loaded yet (I2C) or the other kind is loaded (1-Wire / SPI).
static const char *decw_pins_text(void)
{
  static const char *const generic[DEC_PROTOS] =
  {
    "CH1 = SDA, CH2 = SCL", "CH1 = TX, CH2 = RX", "CH1 = SCLK, CH2 = data", "CH1 = DQ", "CH1 = LIN", "CH1 = CAN",
    "CH1 = DMX (receiver out or Data+)",     //v1.01c9
    "CH1 = DIN (data in of the first LED), GND to the strip"     //v1.01d2
  };
  static char t[100];
  uint32 pr = scope_dec_proto % DEC_PROTOS, i;
  const char *sn = 0, *pins = 0;
  char *p = t, *end = t + sizeof(t) - 1;

  if(pr == DEC_I2C)
  {
    if(!i2cd_n)
      scope_i2c_load_chips();

    if((scope_i2c_chip >= 2) && ((uint32)(scope_i2c_chip - 2) < i2cd_n))
    {
      sn   = i2cd[scope_i2c_chip - 2].shortn;
      pins = i2cd[scope_i2c_chip - 2].pins;
    }
  }
  else if((pr == DEC_1WIRE) || (pr == DEC_SPI))
  {
    uint32 kind = (pr == DEC_1WIRE) ? XC_OW : XC_SPI, f = xc_first(kind), c = *xc_choice(kind);

    if(xc_loaded != (int32)kind)
      xc_load(kind);

    if((c >= f) && ((c - f) < xc_n))
    {
      sn   = xc[c - f].shortn;
      pins = xc[c - f].pins;
    }
  }

  if(sn)
  {
    p = i2c_str(p, sn, end);
    p = i2c_str(p, ": ", end);
  }

  i2c_str(p, (pins && pins[0]) ? pins : generic[pr], end);

  //Swap: CH1 <-> CH2
  if(scope_dec_swap)
  {
    for(i = 0; t[i] && t[i + 1] && t[i + 2]; i++)
    {
      if((t[i] == 'C') && (t[i + 1] == 'H') && ((t[i + 2] == '1') || (t[i + 2] == '2')))
        t[i + 2] = (t[i + 2] == '1') ? '2' : '1';
    }
  }

  return(t);
}
#endif

//v1.01c7: PINS=package,CH1 signal,CH1 pin[,CH2 signal,CH2 pin]; a pin is a number, "-" (none) or "module". The fields
//of a line into f (spaces around them taken away); the number of fields, 0 when it is not this format (more than 5
//fields, an empty one, or a pin that is not a number / - / module): such a line is shown as free text (v1.01c6 files)
#define DECW_PF_LEN   28

static uint32 decw_pin_ok(const char *s)
{
  uint32 i;

  if(i2cd_streq(s, "-") || i2cd_streq(s, "module"))
    return(1);

  for(i = 0; s[i]; i++)
    if((s[i] < '0') || (s[i] > '9'))
      return(0);

  return(i != 0);
}

static uint32 decw_pins_fields(const char *s, char f[5][DECW_PF_LEN])
{
  uint32 n = 0, k;

  while(1)
  {
    if(n >= 5)
      return(0);

    while(*s == ' ')
      s++;

    for(k = 0; *s && (*s != ',') && (k < (DECW_PF_LEN - 1)); s++)
      f[n][k++] = *s;

    while((k > 0) && (f[n][k - 1] == ' '))
      k--;

    f[n][k] = 0;

    if(!k)
      return(0);

    n++;

    //A field too long for the buffer: not this format
    if(*s && (*s != ','))
      return(0);

    if(!*s)
      break;

    s++;
  }

  if((n != 3) && (n != 5))
    return(0);

  if(!decw_pin_ok(f[2]) || ((n == 5) && !decw_pin_ok(f[4])))
    return(0);

  return(n);
}

//One channel: "CHk = signal pin N", "CHk = signal (module)" or "CHk = signal" (pin -)
static char *decw_pins_channel(char *p, char *end, uint32 ch, const char *sig, const char *pin)
{
  p = i2c_str(p, (ch == 1) ? "CH1 = " : "CH2 = ", end);
  p = i2c_str(p, sig, end);

  if(i2cd_streq(pin, "module"))
    p = i2c_str(p, " (module)", end);
  else if(!i2cd_streq(pin, "-"))
  {
    p = i2c_str(p, " pin ", end);
    p = i2c_str(p, pin, end);
  }

  return(p);
}

//v1.01c7: the lines of the probe connections in the decoder window (1 or 2, returned): per PINS line of the chosen chip
//"SHORT (package): CH1 = SDA pin 15, CH2 = SCL pin 16" (Swap: the signals with their pins on the other channel),
//a line in another form as free text "SHORT: text" (CH1 / CH2 exchanged with Swap); without a chip or PINS the roles of
//the channels. The chips are read from the SD card only when not loaded yet (I2C) or the other kind is loaded.
static char decw_pins_buf[2][104];

static uint32 decw_pins_lines(void)
{
  static const char *const generic[DEC_PROTOS] =
  {
    "CH1 = SDA, CH2 = SCL", "CH1 = TX, CH2 = RX", "CH1 = SCLK, CH2 = data", "CH1 = DQ", "CH1 = LIN", "CH1 = CAN",
    "CH1 = DMX (receiver out or Data+)",     //v1.01c9
    "CH1 = DIN (data in of the first LED), GND to the strip",     //v1.01d2
    "CH1 = OUT of the IR receiver (e.g. TSOP382xx), GND to its GND"     //v1.01d7
  };
  char   f[5][DECW_PF_LEN], *t, *p, *end;
  uint32 pr = scope_dec_proto % DEC_PROTOS, i, l, n, lines = 0;
  const char *sn = 0;
  char (*pins)[DEC_PINS] = 0;

  if(pr == DEC_I2C)
  {
    if(!i2cd_n)
      scope_i2c_load_chips();

    if((scope_i2c_chip >= 2) && ((uint32)(scope_i2c_chip - 2) < i2cd_n))
    {
      sn   = i2cd[scope_i2c_chip - 2].shortn;
      pins = i2cd[scope_i2c_chip - 2].pins;
    }
  }
  //else if((pr == DEC_1WIRE) || (pr == DEC_SPI))
  else if(dec_xc_kind() < XC_KINDS)     //v1.01c8: + CAN
  {
    //uint32 kind = (pr == DEC_1WIRE) ? XC_OW : XC_SPI, fi = xc_first(kind), c = *xc_choice(kind);
    uint32 kind = dec_xc_kind(), fi = xc_first(kind), c = *xc_choice(kind);

    if(xc_loaded != (int32)kind)
      xc_load(kind);

    if((c >= fi) && ((c - fi) < xc_n))
    {
      sn   = xc[c - fi].shortn;
      pins = xc[c - fi].pins;
    }
  }

  for(l = 0; (l < 2) && pins && pins[l][0]; l++)
  {
    t   = decw_pins_buf[lines];
    end = t + sizeof(decw_pins_buf[0]) - 1;
    p   = i2c_str(t, sn, end);
    n   = decw_pins_fields(pins[l], f);

    if(n)
    {
      p = i2c_str(p, " (", end);
      p = i2c_str(p, f[0], end);
      p = i2c_str(p, "): ", end);

      if(n == 5)
      {
        //CH1 first: with Swap the second signal is on CH1
        if(scope_dec_swap)
        {
          p = decw_pins_channel(p, end, 1, f[3], f[4]);
          p = i2c_str(p, ", ", end);
          decw_pins_channel(p, end, 2, f[1], f[2]);
        }
        else
        {
          p = decw_pins_channel(p, end, 1, f[1], f[2]);
          p = i2c_str(p, ", ", end);
          decw_pins_channel(p, end, 2, f[3], f[4]);
        }
      }
      else
        decw_pins_channel(p, end, scope_dec_swap ? 2 : 1, f[1], f[2]);
    }
    else
    {
      //Free text (v1.01c6): CH1 <-> CH2 with Swap
      p = i2c_str(p, ": ", end);
      i2c_str(p, pins[l], end);

      if(scope_dec_swap)
      {
        for(i = 0; t[i] && t[i + 1] && t[i + 2]; i++)
        {
          if((t[i] == 'C') && (t[i + 1] == 'H') && ((t[i + 2] == '1') || (t[i + 2] == '2')))
            t[i + 2] = (t[i + 2] == '1') ? '2' : '1';
        }
      }
    }

    lines++;
  }

  if(lines)
    return(lines);

  //Without a chip or PINS: the roles of the channels (Swap exchanges them)
  t = decw_pins_buf[0];
  end = t + sizeof(decw_pins_buf[0]) - 1;
  p = t;

  if(sn)
  {
    p = i2c_str(p, sn, end);
    p = i2c_str(p, ": ", end);
  }

  i2c_str(p, generic[pr], end);

  if(scope_dec_swap)
  {
    for(i = 0; t[i] && t[i + 1] && t[i + 2]; i++)
    {
      if((t[i] == 'C') && (t[i + 1] == 'H') && ((t[i + 2] == '1') || (t[i + 2] == '2')))
        t[i + 2] = (t[i + 2] == '1') ? '2' : '1';
    }
  }

  return(1);
}

//static const int16 decw_proto_y[DEC_PROTOS] = { DECW_THR_Y, DECW_CH_Y, DECW_CH_Y + 44, DECW_A_Y, DECW_B_Y };
//v1.01b4: the protocols evenly in their own frame
//#define DECW_PROTO_STEP 44
//static const int16 decw_proto_y[DEC_PROTOS] = { DECW_THR_Y, DECW_THR_Y + 44, DECW_THR_Y + 88, DECW_THR_Y + 132, DECW_THR_Y + 176 };
//static const int16 decw_proto_y[DEC_PROTOS] = { DECW_THR_Y, DECW_THR_Y + 44, DECW_THR_Y + 88, DECW_THR_Y + 132, DECW_THR_Y + 176, DECW_THR_Y + 220 };     //v1.01c3: + CAN
//v1.01c9: 7 protocols 38 apart (the column ends above the line at y 330)
#define DECW_PROTO_STEP 38
//static const int16 decw_proto_y[DEC_PROTOS] = { DECW_THR_Y, DECW_THR_Y + 38, DECW_THR_Y + 76, DECW_THR_Y + 114, DECW_THR_Y + 152, DECW_THR_Y + 190, DECW_THR_Y + 228 };
//v1.01d2: 8 protocols (+ WS2812) 38 apart, the frame 5 px round them on every side (to y 361)
//static const int16 decw_proto_y[DEC_PROTOS] = { DECW_THR_Y, DECW_THR_Y + 38, DECW_THR_Y + 76, DECW_THR_Y + 114, DECW_THR_Y + 152, DECW_THR_Y + 190, DECW_THR_Y + 228,
//                                                DECW_THR_Y + 266 };
//v1.01d7: 9 protocols (+ IR), the column from y 60 in the Protocol frame (to 403)
static const int16 decw_proto_y[DEC_PROTOS] = { DECW_THR_Y, DECW_THR_Y + 38, DECW_THR_Y + 76, DECW_THR_Y + 114, DECW_THR_Y + 152, DECW_THR_Y + 190, DECW_THR_Y + 228,
                                                DECW_THR_Y + 266, DECW_THR_Y + 304 };
#define DECW_PFRAME_M   5
#define DECW_PFRAME_H   (((DEC_PROTOS - 1) * DECW_PROTO_STEP) + 34 + (2 * DECW_PFRAME_M))
//v1.01d2: the protocols with one line (one threshold row; the second channel row: CAN FD data rate, LIN file)
//#define DECW_ONE_LINE(pr) (((pr) == DEC_CAN) || ((pr) == DEC_LIN) || ((pr) == DEC_WS))
#define DECW_ONE_LINE(pr) (((pr) == DEC_CAN) || ((pr) == DEC_LIN) || ((pr) == DEC_WS) || ((pr) == DEC_IR))     //v1.01d7: + IR

//v1.01b4: colours: HEX and DEC each its own when chosen, the baud rate frame
#define DECW_HEX_COLOR    0x0040A0FF
#define DECW_DEC_COLOR    0x00C080FF
#define DECW_BAUD_FILL    0x00103848
#define DECW_BAUD_EDGE    0x0000C0C0

//v1.01b4: the LIN version names
static const char *const decw_linver[3] = { "Auto", "1.x", "2.x" };

//A button with the left or right arrow icon
static void i2cw_arrow(int32 x, int32 y, uint32 right, uint32 dim)
{
  display_set_fg_color(MIDLEGREY_COLOR);
  display_fill_rounded_rect(x, y, 44, 34, 3);
  display_set_fg_color(dim ? LIGHTGREY1_COLOR : WHITE_COLOR);
  display_set_bg_color(MIDLEGREY_COLOR);
  display_copy_icon_use_colors(right ? Right_icon : Left_icon, x + 10, y + 5, 24, 24);
}

//A row label
static void i2cw_label(int32 y, const char *text, uint32 dim)
{
  display_set_font(&font_3);
  display_set_fg_color(dim ? LIGHTGREY1_COLOR : WHITE_COLOR);
  display_text(I2CW_X + DECW_LX, I2CW_Y + y + 9, (int8 *)text);
}

//A value between the arrows, centred
static void i2cw_value(int32 y, const char *text, uint32 dim)
{
  display_set_font(&font_3);
  display_set_fg_color(dim ? LIGHTGREY1_COLOR : WHITE_COLOR);
  display_text(I2CW_X + ((DECW_BX + DECW_BE) / 2) - ((int32)scope_text_width(text) / 2), I2CW_Y + y + 9, (int8 *)text);
}

//The HEX / DEC row
static void i2cw_hexdec(int32 y)
{
  i2cw_label(y, "Values", 0);
  //i2cw_button(I2CW_X + DECW_BX, I2CW_Y + y, DECW_HALF, "HEX", !scope_i2c_dec, 0);
  //i2cw_button(I2CW_X + DECW_BE - DECW_HALF, I2CW_Y + y, DECW_HALF, "DEC", scope_i2c_dec, 0);
  //v1.01b4: each in its own colour when chosen
  //i2cw_cbutton(I2CW_X + DECW_BX, I2CW_Y + y, DECW_HALF, "HEX", !scope_i2c_dec ? DECW_HEX_COLOR : MIDLEGREY_COLOR, !scope_i2c_dec ? BLACK_COLOR : WHITE_COLOR);
  //i2cw_cbutton(I2CW_X + DECW_BE - DECW_HALF, I2CW_Y + y, DECW_HALF, "DEC", scope_i2c_dec ? DECW_DEC_COLOR : MIDLEGREY_COLOR, scope_i2c_dec ? BLACK_COLOR : WHITE_COLOR);
  //v1.01b6: HEX / DEC / BIN, the format of the data in the labels and the List (the List's Addr / Data set too)
  {
    static const char *const nm[3] = { "HEX", "DEC", "BIN" };
    static const uint32 col[3] = { DECW_HEX_COLOR, DECW_DEC_COLOR, 0x0060D060 };
    uint32 c, f = scope_i2c_fmt_data % 3;

#if 0     //v1.01c3: narrower (66 apart) for the 0x switch in the fourth place
    for(c = 0; c < 3; c++)
      i2cw_cbutton(I2CW_X + DECW_BX + (c * 88), I2CW_Y + y, 84, nm[c], (c == f) ? col[c] : MIDLEGREY_COLOR, (c == f) ? BLACK_COLOR : WHITE_COLOR);
#endif
#if 0     //v1.01c6: HEX, 0x, DEC, BIN as four buttons (the 0x slide switch replaced by a button between HEX and DEC)
    for(c = 0; c < 3; c++)
      i2cw_cbutton(I2CW_X + DECW_BX + (c * 66), I2CW_Y + y, DECW_Q, nm[c], (c == f) ? col[c] : MIDLEGREY_COLOR, (c == f) ? BLACK_COLOR : WHITE_COLOR);

    //v1.01c3: with HEX the switch 0x (on: the labels above the trace with 0x, off: without; the List keeps it)
    if(f == 0)
    {
      display_set_font(&font_3);
      display_set_fg_color(WHITE_COLOR);
      display_text(I2CW_X + DECW_0X_X, I2CW_Y + y + 9, "0x");
      scope_display_slide_button(I2CW_X + DECW_0X_X + 18, I2CW_Y + y + 6, scope_dec_hex0x, DECW_HEX_COLOR);
    }
#endif
    //v1.01c6: places 0 HEX, 1 0x, 2 DEC, 3 BIN (66 apart); 0x in the HEX colour when on (labels with 0x), grey when off,
    //dimmed (grey with grey text, no action) when HEX is not chosen
#if 0     //v1.01c7: HEX and 0x as one split button, below
    for(c = 0; c < 3; c++)
      i2cw_cbutton(I2CW_X + DECW_BX + (decw_fmt_place[c] * 66), I2CW_Y + y, DECW_Q, nm[c], (c == f) ? col[c] : MIDLEGREY_COLOR, (c == f) ? BLACK_COLOR : WHITE_COLOR);

    i2cw_cbutton(I2CW_X + DECW_BX + 66, I2CW_Y + y, DECW_Q, "0x", ((f == 0) && scope_dec_hex0x) ? DECW_HEX_COLOR : MIDLEGREY_COLOR,
                 (f != 0) ? LIGHTGREY1_COLOR : scope_dec_hex0x ? BLACK_COLOR : WHITE_COLOR);
#endif
    //v1.01c7: "HEX | 0x" as one button of 2 x DECW_SPLIT_W with a common frame and a divider (HEX chooses the format, 0x
    //switches the prefix: in the HEX colour when on, grey text and no action without HEX), then DEC and BIN as before
    {
      int32  bx = I2CW_X + DECW_BX, by = I2CW_Y + y;
      uint32 hexon = (f == 0), oxon = (f == 0) && scope_dec_hex0x;

      display_set_fg_color(oxon ? col[0] : MIDLEGREY_COLOR);     //swapped: 0x left, HEX right
      display_fill_rounded_rect(bx, by, 2 * DECW_SPLIT_W, 34, 3);
      display_set_fg_color(hexon ? col[0] : MIDLEGREY_COLOR);
      display_fill_rounded_rect(bx + DECW_SPLIT_W, by, DECW_SPLIT_W, 34, 3);
      display_fill_rect(bx + DECW_SPLIT_W, by, 4, 34);
      display_set_fg_color(0x00303030);
      display_draw_vert_line(bx + DECW_SPLIT_W, by + 1, by + 32);
      display_set_fg_color(LIGHTGREY1_COLOR);
      display_draw_rounded_rect(bx, by, 2 * DECW_SPLIT_W, 34, 3);

      display_set_font(&font_3);
      display_set_fg_color(hexon ? BLACK_COLOR : WHITE_COLOR);
      display_text(bx + DECW_SPLIT_W + ((DECW_SPLIT_W - (int32)scope_text_width("HEX")) / 2), by + 9, "HEX");
      display_set_fg_color(!hexon ? LIGHTGREY1_COLOR : oxon ? BLACK_COLOR : WHITE_COLOR);
      display_text(bx + ((DECW_SPLIT_W - (int32)scope_text_width("0x")) / 2), by + 9, "0x");
    }

    for(c = 1; c < 3; c++)
      i2cw_cbutton(I2CW_X + DECW_BX + (decw_fmt_place[c] * 66), I2CW_Y + y, DECW_Q, nm[c], (c == f) ? col[c] : MIDLEGREY_COLOR, (c == f) ? BLACK_COLOR : WHITE_COLOR);
  }
}

//v1.01b4: the baud rate in a rounded frame between the arrows (a tap on it opens the list of the rates)
//v1.01b5: the corners as the buttons', as wide as the longest rate of the protocol needs (2000000 / 20000) and centred
#define DECW_BAUD_UART_W  76
#define DECW_BAUD_LIN_W   60
#define DECW_BAUD_W(lin)  ((lin) ? DECW_BAUD_LIN_W : DECW_BAUD_UART_W)
//#define DECW_BAUD_X(lin)  (((DECW_BX + DECW_BE) / 2) - (DECW_BAUD_W(lin) / 2))
//v1.01b8: < frame > from the left, Auto on the right
#define DECW_BAUD_X(lin)  (DECW_BX + 50)
#define DECW_BAUD_RX(lin) (DECW_BAUD_X(lin) + DECW_BAUD_W(lin) + 6)
#define DECW_AUTO_W       76
#define DECW_AUTO_X       (DECW_BE - DECW_AUTO_W)

static void i2cw_baud(int32 y, uint32 baud)
{
  char   t[16];
  uint32 lin = (scope_dec_proto == DEC_LIN);

  display_set_fg_color(DECW_BAUD_FILL);
  display_fill_rounded_rect(I2CW_X + DECW_BAUD_X(lin), I2CW_Y + y, DECW_BAUD_W(lin), 34, 3);
  display_set_fg_color(DECW_BAUD_EDGE);
  display_draw_rounded_rect(I2CW_X + DECW_BAUD_X(lin), I2CW_Y + y, DECW_BAUD_W(lin), 34, 3);
  scope_print_decimal(t, baud, 0, 0);
  display_set_font(&font_3);
  display_set_fg_color(YELLOW_COLOR);
  display_text(I2CW_X + DECW_BAUD_X(lin) + (DECW_BAUD_W(lin) / 2) - ((int32)scope_text_width(t) / 2), I2CW_Y + y + 9, (int8 *)t);     //v1.01b8
}

//v1.01b8: the I2C trigger row: Off, NACK, the address (a tap opens the list of the addresses)
static const char *dec_addr_name(uint32 i, char *buf)
{
  i2ct_num(buf, i, 7, scope_i2c_fmt_addr);
  return(buf);
}

//v1.01c8: the CAN rates for the list of the rate frame
static const char *dec_can_baud_name(uint32 i, char *buf)
{
  scope_print_decimal(buf, can_bauds[i % CAN_BAUDS], 0, 0);
  return(buf);
}

//v1.01c9: the CAN FD data rates for the list
static const char *dec_can_dbaud_name(uint32 i, char *buf)
{
  scope_print_decimal(buf, can_dbauds[i % CAN_DBAUDS], 0, 0);
  return(buf);
}

//v1.01c9: the samples per CAN FD data bit at the sample rate now
static double can_dspb_now(void)
{
  uint32 sr = scopesettings.samplerate;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  return((double)sample_rate[sr] / (double)can_dbauds[scope_can_dbaud % CAN_DBAUDS]);
}

//v1.01c8: the samples per CAN bit at the sample rate now
static double can_spb_now(void)
{
  uint32 sr = scopesettings.samplerate;

  if(sr >= (sizeof(sample_rate) / sizeof(sample_rate[0])))
    sr = 0;

  return((double)sample_rate[sr] / (double)can_bauds[scope_can_baud % CAN_BAUDS]);
}

//v1.01c8: the IDs to pick for the CAN trigger: those of the last decoded record, then those of the chosen file
#define CAN_PICK_MAX  64
static uint32 can_pick_id[CAN_PICK_MAX];
static uint32 can_pick_n;

static void can_pick_add(uint32 id)
{
  uint32 k;

  for(k = 0; k < can_pick_n; k++)
    if(can_pick_id[k] == id)
      return;

  if(can_pick_n < CAN_PICK_MAX)
    can_pick_id[can_pick_n++] = id;
}

static const char *dec_can_id_name(uint32 i, char *buf)
{
  char *p = can_id_text(buf, can_pick_id[i] & 0x1FFFFFFF, can_pick_id[i] >> 31, (scope_i2c_fmt_addr == 2) ? 0 : scope_i2c_fmt_addr);

  if(can_pick_id[i] >> 31)
    i2c_str(p, " (29 bit)", buf + 63);

  return(buf);
}

//v1.01c8: the ID of the trigger from a list (the IDs seen in the record and those of the CAN file); 1 when chosen
static uint32 can_trig_pick(void)
{
  uint32 e, k;
  int32  r, cur = -1;

  can_pick_n = 0;

  if(scope_dec_proto == DEC_CAN)
  {
    for(e = 0; e < i2c_nev; e++)
      if((i2c_ev[e].type == DEC_EV_CANFIELD) && (i2c_ev[e].addr == CAN_F_ID))
        can_pick_add(can_ev_id(&i2c_ev[e]) | ((i2c_ev[e].flags & CAN_FL_EXT) ? 0x80000000 : 0));
  }

  if((xc_loaded == XC_CAN) && (scope_can_chip >= 1) && ((uint32)(scope_can_chip - 1) < xc_n))
    for(k = 0; k < xc[scope_can_chip - 1].ncmd; k++)
      can_pick_add(xc[scope_can_chip - 1].cmd[k].id);

  //The ID set now stays in the list
  can_pick_add(scope_can_trig_id);

  for(k = 0; k < can_pick_n; k++)
    if(can_pick_id[k] == scope_can_trig_id)
      cur = (int32)k;

  r = dec_pick(I2CW_X + DECW_BX - 60, I2CW_Y + 20, 300, 9, "Trigger CAN ID", can_pick_n, dec_can_id_name, cur);

  if(r < 0)
    return(0);

  scope_can_trig_id = can_pick_id[r];
  return(1);
}

//v1.01c8: the CAN trigger row: Off, Error, the ID (a tap opens the list of the IDs)
//v1.01d7: a group of rows in a rounded frame (fill and edge as the bands of the List), its title in font_0 on the top
//edge (the edge taken away under it)
static void i2cw_group(int32 x, int32 y, int32 w, int32 h, const char *title)
{
  int32 tw;

  for(tw = 0; title[tw]; tw++);

  tw *= 8;

  display_set_fg_color(DECW_FR_FILL);
  display_fill_rounded_rect(I2CW_X + x, I2CW_Y + y, w, h, 4);
  display_set_fg_color(DECW_FR_EDGE);
  display_draw_rounded_rect(I2CW_X + x, I2CW_Y + y, w, h, 4);
  display_set_fg_color(DECW_FR_FILL);
  display_draw_horz_line(I2CW_Y + y, I2CW_X + x + 10, I2CW_X + x + 10 + tw + 7);
  display_set_font(&font_0);
  display_set_fg_color(DECW_FR_TITLE);
  display_text(I2CW_X + x + 14, I2CW_Y + y - 6, (int8 *)title);
}

//v1.01d7: the text s in font_2 wrapped at its spaces into lines of up to w pixels, at most n lines more; drawn centred
//in the Probes frame from line l on; the lines used after it
#define DECW_PRB_LINES  3
static char decw_wrap_buf[DECW_PRB_LINES][104];

static uint32 decw_wrap(const char *s, uint32 l, int32 w)
{
  uint32 i, sp, cut;
  char  *d;

  while(*s && (l < DECW_PRB_LINES))
  {
    d = decw_wrap_buf[l];

    //The characters while they fit, the last space seen
    for(i = 0, sp = 0, cut = 0; s[i] && (i < 103); i++)
    {
      d[i] = s[i];
      d[i + 1] = 0;

      if((int32)scope_text_width(d) > w)
      {
        cut = 1;
        break;
      }

      if(s[i] == ' ')
        sp = i;
    }

    if(cut && sp)
    {
      //Broken at the last space
      d[sp] = 0;
      i = sp + 1;
    }
    else if(cut)
    {
      //No space: cut in the word (at least one character)
      if(!i)
        i = 1;

      d[i] = 0;
    }
    else
      d[i] = 0;

    s += i;

    while(*s == ' ')
      s++;

    l++;
  }

  return(l);
}

//v1.01d7: the window is drawn off screen (displaybuffer4, not used while the window is open) and only the pixels that
//changed are copied to the screen, each line from its first to its last changed pixel: no flicker, a held Threshold
//button or any button changes only its own part of the screen
static void i2cw_show(void)
{
  uint16 *src = displaybuffer4, *dst = (uint16 *)maindisplaybuffer;
  int32   y, x0, x1, o;

  //The window is x I2CW_X .. I2CW_X + I2CW_W - 1, y I2CW_Y .. I2CW_Y + I2CW_H - 1 (all of it drawn by i2cw_draw)
  for(y = I2CW_Y; y < (I2CW_Y + I2CW_H); y++)
  {
    o = y * SCREEN_WIDTH;

    for(x0 = I2CW_X; (x0 < (I2CW_X + I2CW_W)) && (src[o + x0] == dst[o + x0]); x0++);

    if(x0 >= (I2CW_X + I2CW_W))
      continue;

    for(x1 = I2CW_X + I2CW_W - 1; src[o + x1] == dst[o + x1]; x1--);

    memcpy(&dst[o + x0], &src[o + x0], (uint32)(x1 - x0 + 1) * 2);
  }

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
}

//v1.01d8: the IR trigger: Off, the address, the key (address and command); the address or key from a list of those in
//the record and those of the remote files (the chosen remote's only when one is chosen)
#define IRT_MAX   64
static uint8  irt_proto[IRT_MAX];
static uint16 irt_addr[IRT_MAX], irt_cmd[IRT_MAX];
static uint32 irt_n, irt_key;

static void irt_add(uint32 p, uint32 a, uint32 c)
{
  uint32 i;

  if(!irt_key)
    c = 0;

  for(i = 0; i < irt_n; i++)
    if((irt_proto[i] == p) && (irt_addr[i] == a) && (irt_cmd[i] == c))
      return;

  if(irt_n < IRT_MAX)
  {
    irt_proto[irt_n] = (uint8)p;
    irt_addr[irt_n]  = (uint16)a;
    irt_cmd[irt_n]   = (uint16)c;
    irt_n++;
  }
}

//The protocol choice (2..) of a remote's PROTO, 0 none
static uint32 ir_proto_of(const char *name)
{
  uint32 i;

  for(i = 0; i < irp_n; i++)
    if(!irp[i].err[0] && i2cd_streq(irp[i].name, name))
      return(i + 2);

  return(0);
}

//The key's name of a protocol, address and command in the remotes (the chosen one, or any), 0 none
static const char *ir_lookup_key(uint32 p, uint32 a, uint32 c)
{
  uint32 i, k;

  for(i = 0; i < irr_n; i++)
  {
    if(irr[i].err[0] || (irr[i].addr != a) || (ir_proto_of(irr[i].proto) != p) || ((scope_ir_rem >= 2) && (i != (uint32)(scope_ir_rem - 2))))
      continue;

    for(k = 0; k < irr[i].nkeys; k++)
      if(irr[i].kcode[k] == c)
        return(irr[i].kname[k]);
  }

  return(0);
}

//The text of a trigger choice: "NEC 0x04", a key "NEC 0x04 Power" (or the command)
static char *irt_text(char *b, uint32 p, uint32 a, uint32 c, uint32 key)
{
  const char *kn;
  char *q = i2c_str(b, ir_pname(p), b + 63);

  q = i2c_str(q, " ", b + 63);
  q = i2ct_num(q, a, (a > 0xFF) ? 16 : 8, scope_i2c_fmt_addr);

  if(key)
  {
    q  = i2c_str(q, " ", b + 63);
    kn = ir_lookup_key(p, a, c);
    q  = kn ? i2c_str(q, kn, b + 63) : i2ct_num(q, c, (c > 0xFF) ? 16 : 8, scope_i2c_fmt_data);
  }

  return(q);
}

static const char *irt_name(uint32 i, char *b)
{
  irt_text(b, irt_proto[i], irt_addr[i], irt_cmd[i], irt_key);
  return(b);
}

//The list of the addresses (key 0) or keys (key 1): 1 when one was taken (the trigger set to it)
static uint32 ir_trig_pick(uint32 key)
{
  uint32 e, i, k, p;
  int32  r, cur = -1;

  irt_n   = 0;
  irt_key = key;

  if(!ir_files_loaded)
    ir_files_load();

  dec_decode();

  for(e = 0; e < i2c_nev; e++)
    if((i2c_ev[e].type == DEC_EV_IRFRAME) && !(i2c_ev[e].flags & (IR_FL_UNKNOWN | IR_FL_NOPREV)) && (i2c_ev[e].line >= 2))
      irt_add(i2c_ev[e].line, i2c_ev[e].v16, i2c_ev[e].a10);

  for(i = 0; i < irr_n; i++)
  {
    if(irr[i].err[0] || ((scope_ir_rem >= 2) && (i != (uint32)(scope_ir_rem - 2))) || !(p = ir_proto_of(irr[i].proto)))
      continue;

    if(!key)
      irt_add(p, irr[i].addr, 0);
    else
      for(k = 0; k < irr[i].nkeys; k++)
        irt_add(p, irr[i].addr, irr[i].kcode[k]);
  }

  //The one set now stays in the list
  if(scope_ir_trig_proto >= 2)
    irt_add(scope_ir_trig_proto, scope_ir_trig_addr, scope_ir_trig_cmd);

  for(i = 0; i < irt_n; i++)
    if((irt_proto[i] == scope_ir_trig_proto) && (irt_addr[i] == scope_ir_trig_addr) && (!key || (irt_cmd[i] == scope_ir_trig_cmd)))
      cur = (int32)i;

  if(!irt_n)
    return(0);

  r = dec_pick(I2CW_X + 40, I2CW_Y + 20, 400, 9, key ? "Trigger IR key" : "Trigger IR address", irt_n, irt_name, cur);

  if(r < 0)
    return(0);

  scope_ir_trig_proto = irt_proto[r];
  scope_ir_trig_addr  = irt_addr[r];

  if(key)
    scope_ir_trig_cmd = irt_cmd[r];

  scope_ir_trig = (uint8)(key ? 2 : 1);
  return(1);
}

//v1.01d8: the IR window (whole screen) from the decoder window: the screen kept in displaybuffer2 (the List is not open
//then) and put back after it
static void i2cw_ir_pick(void)
{
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer2);
  display_copy_rect_from_screen(0, 0, 800, 480);

  ir_pick_window();

  display_set_source_buffer(displaybuffer2);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

//The IR trigger row: Off, the address, the key
static void i2cw_ir_trigger_row(int32 y)
{
  char t[64];
  const char *kn = ir_lookup_key(scope_ir_trig_proto, scope_ir_trig_addr, scope_ir_trig_cmd);

  i2cw_label(y, "Trigger", 0);
  i2cw_button(I2CW_X + DECW_BX, I2CW_Y + y, 84, "Off", scope_ir_trig == 0, 0);
  i2c_str(i2ct_num(i2c_str(t, "A ", t + 63), scope_ir_trig_addr, (scope_ir_trig_addr > 0xFF) ? 16 : 8, (scope_i2c_fmt_addr == 2) ? 0 : scope_i2c_fmt_addr), "", t + 63);
  i2cw_button(I2CW_X + DECW_BX + 88, I2CW_Y + y, 84, t, scope_ir_trig == 1, 0);

  if(kn)
  {
    i2c_str(t, kn, t + 9);     //up to 9 characters fit
  }
  else
    i2ct_num(i2c_str(t, "C ", t + 63), scope_ir_trig_cmd, (scope_ir_trig_cmd > 0xFF) ? 16 : 8, (scope_i2c_fmt_data == 2) ? 0 : scope_i2c_fmt_data);

  i2cw_button(I2CW_X + DECW_BX + 176, I2CW_Y + y, 84, t, scope_ir_trig == 2, 0);
}

static void i2cw_can_trigger_row(int32 y)
{
  char t[24], *p;

  i2cw_label(y, "Trigger", 0);
  i2cw_button(I2CW_X + DECW_BX, I2CW_Y + y, 84, "Off", scope_can_trig == 0, 0);
  i2cw_button(I2CW_X + DECW_BX + 88, I2CW_Y + y, 84, "Error", scope_can_trig == 1, 0);
  p = can_id_text(t, scope_can_trig_id & 0x1FFFFFFF, scope_can_trig_id >> 31, (scope_i2c_fmt_addr == 2) ? 0 : scope_i2c_fmt_addr);
  (void)p;
  i2cw_button(I2CW_X + DECW_BX + 176, I2CW_Y + y, 84, t, scope_can_trig == 2, 0);
}

static void i2cw_trigger_row(int32 y)
{
  char t[24];

  i2cw_label(y, "Trigger", 0);
  i2cw_button(I2CW_X + DECW_BX, I2CW_Y + y, 84, "Off", scope_dec_trig == 0, 0);
  i2cw_button(I2CW_X + DECW_BX + 88, I2CW_Y + y, 84, "NACK", scope_dec_trig == 1, 0);
  dec_addr_name(scope_dec_trig_addr, t);
  i2cw_button(I2CW_X + DECW_BX + 176, I2CW_Y + y, 84, t, scope_dec_trig == 2, 0);
}

static void i2cw_draw(void)
{
  static const char *const chname[DEC_PROTOS][2] =
  {
    { "SDA", "SCL" }, { "TX", "RX" }, { "SCLK", "Data" }, { "Line", "-" }, { "Line", "-" },
    { "Line", "-" },    //v1.01c3: CAN
    { "Line", "-" },    //v1.01c9: DMX
    { "DIN", "-" },     //v1.01d2: WS2812
    { "OUT", "-" }      //v1.01d7: IR (the receiver output)
  };
  static const char *const parname[3] = { "None", "Even", "Odd" };
  char   t[24], *q;
  uint32 c, dim = scope_i2c_thr_auto, pr = scope_dec_proto % DEC_PROTOS, role;
  int32  y;

  //display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_screen_buffer(displaybuffer4);     //v1.01d7: off screen, i2cw_show copies what changed
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(I2CW_X, I2CW_Y, I2CW_W, I2CW_H);
  display_set_fg_color(dec_colors[pr]);
  display_draw_rect(I2CW_X, I2CW_Y, I2CW_W, I2CW_H);

  //v1.01d7: the frames of the groups first (their fills under the buttons)
  i2cw_group(DECW_GL_X, DECW_IN_Y, DECW_GL_W, DECW_IN_H, "Input");
  i2cw_group(DECW_GL_X, DECW_SET_Y, DECW_GL_W, DECW_SET_H, "Setup");
  i2cw_group(DECW_GL_X, DECW_LINE_Y, DECW_GL_W, DECW_PRB_H, "Probes");
  i2cw_group(DECW_GP_X, DECW_IN_Y, DECW_GP_W, (DECW_THR_Y - DECW_IN_Y) + ((DEC_PROTOS - 1) * DECW_PROTO_STEP) + 34 + 7, "Protocol");

  display_set_font(&font_3);
  display_set_fg_color(dec_colors[pr]);
  display_text(I2CW_X + DECW_LX, I2CW_Y + 14, "Decoder");
  i2cw_cbutton(I2CW_X + DECW_SWX, I2CW_Y + 6, DECW_PW, "Swap", scope_dec_swap ? YELLOW_COLOR : MIDLEGREY_COLOR, scope_dec_swap ? BLACK_COLOR : WHITE_COLOR);

  //v1.01d1: Live of the List (green when on), right of the title
  i2cw_cbutton(I2CW_X + DECW_LIVE_X, I2CW_Y + 6, DECW_Q, "Live", dec_live ? GREEN_COLOR : MIDLEGREY_COLOR, dec_live ? BLACK_COLOR : WHITE_COLOR);

  //v1.01c8: CAN: the line RX / TX of a transceiver (dominant low) or CAN_H (dominant high), left of Swap
  if(pr == DEC_CAN)
    i2cw_cbutton(I2CW_X + DECW_CANLINE_X, I2CW_Y + 6, DECW_PW, scope_can_inv ? "CAN_H" : "RX/TX", scope_can_inv ? YELLOW_COLOR : MIDLEGREY_COLOR,
                 scope_can_inv ? BLACK_COLOR : WHITE_COLOR);

  //v1.01c9: DMX: Norm (receiver output or Data+, idle high) or Inv (Data-) at the same place
  if(pr == DEC_DMX)
    i2cw_cbutton(I2CW_X + DECW_CANLINE_X, I2CW_Y + 6, DECW_PW, scope_dmx_inv ? "Inv" : "Norm", scope_dmx_inv ? YELLOW_COLOR : MIDLEGREY_COLOR,
                 scope_dmx_inv ? BLACK_COLOR : WHITE_COLOR);

  //v1.01d8: IR: the labels above the trace with the keys' names (yellow when on)
  if(pr == DEC_IR)
    i2cw_cbutton(I2CW_X + DECW_CANLINE_X, I2CW_Y + 6, DECW_PW, "Names", scope_ir_names ? YELLOW_COLOR : MIDLEGREY_COLOR,
                 scope_ir_names ? BLACK_COLOR : WHITE_COLOR);
  //v1.01b4: OFF in white on red
  i2cw_cbutton(I2CW_X + DECW_PX, I2CW_Y + 6, DECW_PW, scope_i2c_enabled ? "ON" : "OFF", scope_i2c_enabled ? GREEN_COLOR : 0x00C02020,
               scope_i2c_enabled ? BLACK_COLOR : WHITE_COLOR);

#if 0     //v1.01d7: the groups in their frames (i2cw_group above)
  //v1.01b4: the top row set apart as the bottom one
  display_set_fg_color(0x00505050);
  display_draw_horz_line(I2CW_Y + DECW_TOP_LINE, I2CW_X + 8, I2CW_X + I2CW_W - 8);

  //v1.01b4: the protocols in one frame
  display_set_fg_color(0x00707070);
  //display_draw_rounded_rect(I2CW_X + DECW_PX - 5, I2CW_Y + DECW_THR_Y - 5, DECW_PW + 10, (DEC_PROTOS * DECW_PROTO_STEP) + 2, 3);
  //v1.01d2: the same margin above, below and at the sides (was 1 px below the last button)
  display_draw_rounded_rect(I2CW_X + DECW_PX - DECW_PFRAME_M, I2CW_Y + DECW_THR_Y - DECW_PFRAME_M, DECW_PW + (2 * DECW_PFRAME_M), DECW_PFRAME_H, 3);
#endif

  //Protocols in a column under ON / OFF, each in its own colour when chosen
  for(c = 0; c < DEC_PROTOS; c++)
    i2cw_cbutton(I2CW_X + DECW_PX, I2CW_Y + decw_proto_y[c], DECW_PW, dec_names[c], (c == pr) ? dec_colors[c] : MIDLEGREY_COLOR, (c == pr) ? BLACK_COLOR : WHITE_COLOR);

  i2cw_label(DECW_THR_Y, "Threshold", 0);
  //i2cw_button(I2CW_X + DECW_BX, I2CW_Y + DECW_THR_Y, DECW_HALF, "Auto 50%", scope_i2c_thr_auto, 0);
  //v1.01b4: Auto in green
  i2cw_cbutton(I2CW_X + DECW_BX, I2CW_Y + DECW_THR_Y, DECW_HALF, "Auto 50%", scope_i2c_thr_auto ? GREEN_COLOR : MIDLEGREY_COLOR, scope_i2c_thr_auto ? BLACK_COLOR : WHITE_COLOR);
  i2cw_button(I2CW_X + DECW_BE - DECW_HALF, I2CW_Y + DECW_THR_Y, DECW_HALF, "Manual", !scope_i2c_thr_auto, 0);

  for(c = 0; c < 2; c++)
  {
    //v1.01c9: CAN: only the channel of the line (CH2 with Swap) in the first row, the FD data rate in the second
    //if((pr == DEC_CAN) && (c != scope_dec_swap))
    if(DECW_ONE_LINE(pr) && (c != scope_dec_swap))     //v1.01d2: + LIN (its file in the second row), WS2812
      continue;

    //The channel and its role (Swap)
    role = c ^ scope_dec_swap;
    //y = DECW_CH_Y + (c * 44);
    //y = (pr == DEC_CAN) ? DECW_CH_Y : (DECW_CH_Y + (c * 44));     //v1.01c9
    y = DECW_ONE_LINE(pr) ? DECW_CH_Y : (DECW_CH_Y + (c * 44));     //v1.01d2
    q = i2c_str(t, c ? "CH2 " : "CH1 ", t + 23);
    i2c_str(q, chname[pr][role], t + 23);
    i2cw_label(y, t, dim);
    i2cw_arrow(I2CW_X + DECW_BX, I2CW_Y + y, 0, dim);
    i2cw_volts(t, scope_i2c_thr_mv[c]);
    i2cw_value(y, t, dim);
    i2cw_arrow(I2CW_X + DECW_BE - 44, I2CW_Y + y, 1, dim);
  }

  if((pr == DEC_UART) || (pr == DEC_LIN))
  {
    i2cw_label(DECW_A_Y, "Baud rate", 0);
    i2cw_arrow(I2CW_X + DECW_BX, I2CW_Y + DECW_A_Y, 0, 0);
    //scope_print_decimal(t, (pr == DEC_LIN) ? lin_bauds[scope_lin_baud % LIN_BAUDS] : uart_bauds[scope_uart_baud % UART_BAUDS], 0, 0);
    //i2cw_value(DECW_A_Y, t, 0);
    i2cw_baud(DECW_A_Y, (pr == DEC_LIN) ? lin_bauds[scope_lin_baud % LIN_BAUDS] : uart_bauds[scope_uart_baud % UART_BAUDS]);     //v1.01b4
    //i2cw_arrow(I2CW_X + DECW_BE - 44, I2CW_Y + DECW_A_Y, 1, 0);
    i2cw_arrow(I2CW_X + DECW_BAUD_RX(pr == DEC_LIN), I2CW_Y + DECW_A_Y, 1, 0);     //v1.01b8: right after the frame
    i2cw_cbutton(I2CW_X + DECW_AUTO_X, I2CW_Y + DECW_A_Y, DECW_AUTO_W, "Auto", GREEN_COLOR, BLACK_COLOR);     //v1.01b8: measured
  }

  if(pr == DEC_UART)
  {
    i2cw_label(DECW_B_Y, "Format", 0);
    i2cw_button(I2CW_X + DECW_BX,       I2CW_Y + DECW_B_Y, DECW_Q, scope_uart_7bit ? "7 bit" : "8 bit", 1, 0);
    i2cw_button(I2CW_X + DECW_BX + 66,  I2CW_Y + DECW_B_Y, DECW_Q, parname[scope_uart_parity % 3], scope_uart_parity != 0, 0);
    i2cw_button(I2CW_X + DECW_BX + 132, I2CW_Y + DECW_B_Y, DECW_Q, scope_uart_stop2 ? "2 stop" : "1 stop", 1, 0);
    i2cw_button(I2CW_X + DECW_BX + 198, I2CW_Y + DECW_B_Y, DECW_Q, scope_uart_inv ? "Inv" : "Norm", scope_uart_inv, 0);
    i2cw_hexdec(DECW_C_Y);
  }
  else if(pr == DEC_LIN)
  {
    //v1.01b4: the version (which checksum is right)
    i2cw_label(DECW_B_Y, "Version", 0);

    for(c = 0; c < 3; c++)
      i2cw_button(I2CW_X + DECW_BX + (c * 88), I2CW_Y + DECW_B_Y, 84, decw_linver[c], scope_lin_ver == c, 0);

    i2cw_hexdec(DECW_C_Y);

    //v1.01d2: the file of \chips\lin (chip and its configuration, e.g. AR6000 LIN1 version A) in the second channel row;
    //a tap opens the list of the files
    i2cw_label(DECW_CH_Y + 44, "Chip", 0);
    //i2cw_cbutton(I2CW_X + DECW_BX, I2CW_Y + DECW_CH_Y + 44, DECW_BE - DECW_BX, (scope_lin_chip && xc_chosen[XC_LIN][0]) ? xc_chosen[XC_LIN] : "Off",
    //             (scope_lin_chip && xc_chosen[XC_LIN][0]) ? 0x0040C040 : MIDLEGREY_COLOR, (scope_lin_chip && xc_chosen[XC_LIN][0]) ? BLACK_COLOR : WHITE_COLOR);
    //v1.01d7: Auto (checksum version only), Off (raw frames) or the file; a tap opens the window with the tabs
    {
      uint32 file = (scope_lin_chip >= 2) && xc_chosen[XC_LIN][0];

      i2cw_cbutton(I2CW_X + DECW_BX, I2CW_Y + DECW_CH_Y + 44, DECW_BE - DECW_BX, file ? xc_chosen[XC_LIN] : (scope_lin_chip == 1) ? "Off (raw frames)" : "Auto (version only)",
                   file ? 0x0040C040 : MIDLEGREY_COLOR, file ? BLACK_COLOR : WHITE_COLOR);
    }
  }
  else if(pr == DEC_WS)
  {
    //v1.01d2: WS2812: the order of the colours (the bit rate is found by itself: 800 / 400 kbit/s)
    i2cw_label(DECW_A_Y, "Order", 0);

    for(c = 0; c < WS_ORDERS; c++)
      i2cw_button(I2CW_X + DECW_BX + (c * 88), I2CW_Y + DECW_A_Y, 84, ws_order_names[c], scope_ws_order == c, 0);

    i2cw_hexdec(DECW_B_Y);
  }
  else if(pr == DEC_SPI)
  {
    i2cw_label(DECW_A_Y, "Mode", 0);

    for(c = 0; c < 4; c++)
    {
      t[0] = '0' + c;
      t[1] = 0;
      i2cw_button(I2CW_X + DECW_BX + (c * 66), I2CW_Y + DECW_A_Y, DECW_Q, t, scope_spi_mode == c, 0);
    }

    i2cw_label(DECW_B_Y, "Bits", 0);
    i2cw_button(I2CW_X + DECW_BX,       I2CW_Y + DECW_B_Y, DECW_Q, "MSB", !scope_spi_lsb, 0);
    i2cw_button(I2CW_X + DECW_BX + 66,  I2CW_Y + DECW_B_Y, DECW_Q, "LSB", scope_spi_lsb, 0);
    i2cw_button(I2CW_X + DECW_BX + 132, I2CW_Y + DECW_B_Y, DECW_Q, "8 bit", !scope_spi_16, 0);
    i2cw_button(I2CW_X + DECW_BX + 198, I2CW_Y + DECW_B_Y, DECW_Q, "16 bit", scope_spi_16, 0);
    i2cw_hexdec(DECW_C_Y);
  }
  else if(pr == DEC_1WIRE)
  {
    i2cw_label(DECW_A_Y, "Speed", 0);
    i2cw_button(I2CW_X + DECW_BX, I2CW_Y + DECW_A_Y, DECW_HALF, "Standard", !scope_ow_overdrive, 0);
    i2cw_button(I2CW_X + DECW_BE - DECW_HALF, I2CW_Y + DECW_A_Y, DECW_HALF, "Overdrive", scope_ow_overdrive, 0);
    i2cw_hexdec(DECW_B_Y);
  }
  else if(pr == DEC_CAN)
  {
#if 0     //v1.01c8: the CAN decoder's rows
    //v1.01c3: CAN chosen, its decoder comes later
    display_set_font(&font_3);
    display_set_fg_color(LIGHTGREY1_COLOR);
    display_text(I2CW_X + DECW_LX, I2CW_Y + DECW_A_Y + 9, "CAN decoder: not yet");
#endif
    //v1.01c8: the bit rate (< frame >, a tap on the frame: the list, Auto: measured), the values, the trigger; the
    //line polarity (RX / TX or CAN_H) is the button left of Swap
    i2cw_label(DECW_A_Y, "Bit rate", 0);
    i2cw_arrow(I2CW_X + DECW_BX, I2CW_Y + DECW_A_Y, 0, 0);
    i2cw_baud(DECW_A_Y, can_bauds[scope_can_baud % CAN_BAUDS]);
    i2cw_arrow(I2CW_X + DECW_BAUD_RX(0), I2CW_Y + DECW_A_Y, 1, 0);
    i2cw_cbutton(I2CW_X + DECW_AUTO_X, I2CW_Y + DECW_A_Y, DECW_AUTO_W, "Auto", GREEN_COLOR, BLACK_COLOR);
    i2cw_hexdec(DECW_B_Y);
    i2cw_can_trigger_row(DECW_C_Y);

    //v1.01c9: the CAN FD data rate (FD frames are found by themselves) in the second channel row
    i2cw_label(DECW_CH_Y + 44, "FD data", 0);
    i2cw_arrow(I2CW_X + DECW_BX, I2CW_Y + DECW_CH_Y + 44, 0, 0);
    i2cw_baud(DECW_CH_Y + 44, can_dbauds[scope_can_dbaud % CAN_DBAUDS]);
    i2cw_arrow(I2CW_X + DECW_BAUD_RX(0), I2CW_Y + DECW_CH_Y + 44, 1, 0);
    i2cw_cbutton(I2CW_X + DECW_AUTO_X, I2CW_Y + DECW_CH_Y + 44, DECW_AUTO_W, "Auto", GREEN_COLOR, BLACK_COLOR);
  }
  else if(pr == DEC_IR)
  {
    //v1.01d7: IR: the protocol (a tap opens the list: Auto, Off, NEC ...), the values
    //i2cw_label(DECW_A_Y, "Protocol", 0);
    //i2cw_cbutton(I2CW_X + DECW_BX, I2CW_Y + DECW_A_Y, DECW_BE - DECW_BX, ir_choice_name(scope_ir_proto, t), IR_COLOR, BLACK_COLOR);
    //i2cw_hexdec(DECW_B_Y);
    //v1.01d8: the protocol and the remote of the files (a tap opens their window), the values, the trigger
    if(!ir_files_loaded)
      ir_files_load();

    i2cw_label(DECW_A_Y, "Protocol", 0);
    i2cw_cbutton(I2CW_X + DECW_BX, I2CW_Y + DECW_A_Y, DECW_BE - DECW_BX, (scope_ir_proto == 0) ? "Auto (by the leader)" :
                 (scope_ir_proto == 1) ? "Off (mark / space lengths)" : ir_pname(scope_ir_proto), IR_COLOR, BLACK_COLOR);
    i2cw_label(DECW_CH_Y + 44, "Remote", 0);
    i2cw_cbutton(I2CW_X + DECW_BX, I2CW_Y + DECW_CH_Y + 44, DECW_BE - DECW_BX, (scope_ir_rem == 0) ? "Auto (by the address)" :
                 (scope_ir_rem == 1) ? "Off (no key names)" : ((uint32)(scope_ir_rem - 2) < irr_n) ? irr[scope_ir_rem - 2].name : ir_rem_short(),
                 (scope_ir_rem >= 2) ? 0x0040C040 : MIDLEGREY_COLOR, (scope_ir_rem >= 2) ? BLACK_COLOR : WHITE_COLOR);
    i2cw_hexdec(DECW_B_Y);
    i2cw_ir_trigger_row(DECW_C_Y);
    (void)t;
  }
  else if(pr == DEC_DMX)
  {
    //v1.01c9: DMX512 has a fixed rate and format; the line Norm / Inv is the button left of Swap
    i2cw_label(DECW_A_Y, "Bit rate", 0);
    display_set_font(&font_3);
    display_set_fg_color(YELLOW_COLOR);
    display_text(I2CW_X + DECW_BX, I2CW_Y + DECW_A_Y + 9, "250 kbit/s, 8N2 (fixed)");
    i2cw_hexdec(DECW_B_Y);
  }
  else
  {
    i2cw_label(DECW_A_Y, "Address", 0);
    i2cw_button(I2CW_X + DECW_BX, I2CW_Y + DECW_A_Y, DECW_HALF, "7 bit", !scope_i2c_addr10, 0);
    i2cw_button(I2CW_X + DECW_BE - DECW_HALF, I2CW_Y + DECW_A_Y, DECW_HALF, "10 bit", scope_i2c_addr10, 0);
    i2cw_hexdec(DECW_B_Y);
    i2cw_trigger_row(DECW_C_Y);     //v1.01b8
  }

  //List and Close set apart: List blue, Close red
  //display_set_fg_color(0x00505050);
  //display_draw_horz_line(I2CW_Y + DECW_LINE_Y, I2CW_X + 8, I2CW_X + I2CW_W - 8);
  //i2cw_cbutton(I2CW_X + DECW_LIST_X, I2CW_Y + DECW_LIST_Y, 120, "List", 0x002070D0, WHITE_COLOR);
  //i2cw_cbutton(I2CW_X + DECW_CLOSE_X, I2CW_Y + DECW_LIST_Y, 120, "Close", 0x00A03030, WHITE_COLOR);
  //v1.01d7: under the left frames (the protocol column may go down to the bottom)
  i2cw_cbutton(I2CW_X + DECW_LIST_X, I2CW_Y + DECW_LIST_Y, DECW_LC_W, "List", 0x002070D0, WHITE_COLOR);
  i2cw_cbutton(I2CW_X + DECW_CLOSE_X, I2CW_Y + DECW_LIST_Y, DECW_LC_W, "Close", 0x00A03030, WHITE_COLOR);

  //v1.01c6: the probe connections of the protocol (and of the chosen chip) under the line
  display_set_font(&font_2);
  display_set_fg_color(dec_colors[pr]);
  //display_text(I2CW_X + DECW_LX, I2CW_Y + DECW_LINE_Y + 10, (int8 *)decw_pins_text());
  //v1.01c7: one or two lines, each centred in the window (two: 16 px apart between the line and List / Close)
  //v1.01c8: CAN with fewer than 3 samples per bit: a warning instead of the pins
  //if((pr == DEC_CAN) && (can_spb_now() < 3.0))
#if 0     //v1.01d7: in the Probes frame, wrapped (below)
  if((pr == DEC_CAN) && ((can_spb_now() < 3.0) || (can_dspb_now() < 3.0)))     //v1.01c9: + the FD data rate
  {
    //const char *w = "Fewer than 3 samples per CAN bit: use a shorter time/div";
    const char *w = (can_spb_now() < 3.0) ? "Fewer than 3 samples per CAN bit: use a shorter time/div" :
                                            "Fewer than 3 samples per FD data bit (BRS frames): shorter time/div";

    display_set_fg_color(RED_COLOR);
    display_text(I2CW_X + ((I2CW_W - (int32)scope_text_width(w)) / 2), I2CW_Y + DECW_LINE_Y + 12, (int8 *)w);
  }
  else
  {
    uint32 nl = decw_pins_lines(), l;
    int32  ly = (nl > 1) ? (DECW_LINE_Y + 4) : (DECW_LINE_Y + 12);

    for(l = 0; l < nl; l++)
    {
      int32 tw = (int32)scope_text_width(decw_pins_buf[l]);

      display_text(I2CW_X + ((tw < (I2CW_W - 16)) ? ((I2CW_W - tw) / 2) : 8), I2CW_Y + ly + (int32)(l * 16), (int8 *)decw_pins_buf[l]);
    }
  }
#endif
  //v1.01d7: the probe connections (or the CAN warning in red) in the Probes frame, wrapped to its width, centred
  {
    uint32 nl = 0, l;
    int32  ly;

    if((pr == DEC_CAN) && ((can_spb_now() < 3.0) || (can_dspb_now() < 3.0)))
    {
      display_set_fg_color(RED_COLOR);
      nl = decw_wrap((can_spb_now() < 3.0) ? "Fewer than 3 samples per CAN bit: use a shorter time/div" :
                                             "Fewer than 3 samples per FD data bit (BRS frames): shorter time/div", 0, DECW_GL_W - 16);
    }
    else
    {
      uint32 np = decw_pins_lines();

      for(l = 0; l < np; l++)
        nl = decw_wrap(decw_pins_buf[l], nl, DECW_GL_W - 16);
    }

    ly = DECW_LINE_Y + 5 + ((DECW_PRB_H - 7 - (int32)(nl * 16)) / 2);

    for(l = 0; l < nl; l++)
      display_text(I2CW_X + DECW_GL_X + ((DECW_GL_W - (int32)scope_text_width(decw_wrap_buf[l])) / 2), I2CW_Y + ly + (int32)(l * 16) + 1,
                   (int8 *)decw_wrap_buf[l]);
  }

  i2cw_show();     //v1.01d7
}

static uint32 i2cw_in(int32 x, int32 y, int32 bx, int32 by, int32 bw)
{
  return((x >= (I2CW_X + bx)) && (x < (I2CW_X + bx + bw)) && (y >= (I2CW_Y + by)) && (y < (I2CW_Y + by + 34)));
}

//The HEX / DEC row touched: 1 when handled
static uint32 i2cw_hexdec_touch(int32 x, int32 y, int32 ry)
{
#if 0     //v1.01c3: 66 apart and the 0x switch, below
  //v1.01b6: HEX / DEC / BIN, 88 apart; the addresses take the same format
  if((y >= (I2CW_Y + ry)) && (y < (I2CW_Y + ry + 34)) && (x >= (I2CW_X + DECW_BX)) && (x < (I2CW_X + DECW_BX + 264)))
  {
    scope_i2c_fmt_data = (uint8)(((x - (I2CW_X + DECW_BX)) / 88) % 3);
    scope_i2c_fmt_addr = scope_i2c_fmt_data;
    scope_i2c_dec      = (scope_i2c_fmt_data == 1);
    return(1);
  }
#endif

  if((y < (I2CW_Y + ry)) || (y >= (I2CW_Y + ry + 34)))
    return(0);

#if 0     //v1.01c6: four places HEX, 0x, DEC, BIN, below
  //v1.01c3: HEX / DEC / BIN, 66 apart; the addresses take the same format
  if((x >= (I2CW_X + DECW_BX)) && (x < (I2CW_X + DECW_0X_X)))
  {
    scope_i2c_fmt_data = (uint8)(((x - (I2CW_X + DECW_BX)) / 66) % 3);
    scope_i2c_fmt_addr = scope_i2c_fmt_data;
    scope_i2c_dec      = (scope_i2c_fmt_data == 1);
    return(1);
  }

  //v1.01c3: the 0x switch (only with HEX)
  if(((scope_i2c_fmt_data % 3) == 0) && (x >= (I2CW_X + DECW_0X_X)) && (x < (I2CW_X + DECW_0X_X + 66)))
  {
    scope_dec_hex0x ^= 1;
    return(1);
  }
#endif

  //v1.01c6: place 0 HEX, 1 the 0x button (only with HEX), 2 DEC, 3 BIN; the addresses take the same format
  if((x >= (I2CW_X + DECW_BX)) && (x < (I2CW_X + DECW_BX + (4 * 66))))
  {
    //uint32 p = (uint32)(x - (I2CW_X + DECW_BX)) / 66;
    //v1.01c7: the halves of "HEX | 0x" are DECW_SPLIT_W wide; DEC and BIN at places 2 and 3 as before
    uint32 dx = (uint32)(x - (I2CW_X + DECW_BX));
    uint32 p  = (dx < DECW_SPLIT_W) ? 1 : (dx < (2 * DECW_SPLIT_W)) ? 0 : (dx / 66);     //swapped: left half 0x, right half HEX

    if(p < 2 && (dx >= (2 * DECW_SPLIT_W)))
      return(1);

    if(p == 1)
    {
      if((scope_i2c_fmt_data % 3) == 0)
        scope_dec_hex0x ^= 1;

      return(1);
    }

    scope_i2c_fmt_data = (p == 0) ? 0 : (p == 2) ? 1 : 2;
    scope_i2c_fmt_addr = scope_i2c_fmt_data;
    scope_i2c_dec      = (scope_i2c_fmt_data == 1);
    return(1);
  }

  return(0);
}

//v1.01d6: a held threshold button repeats: 1 when the touch is still there after ms milliseconds, 0 when it went away
static uint32 i2cw_still_held(uint32 ms)
{
  uint32 t0 = timer0_get_ticks();

  while((timer0_get_ticks() - t0) < ms)
  {
    tp_i2c_read_status();

    if(!havetouch)
      return(0);
  }

  return(1);
}

//v1.01f7: the Decode button of the CTRL menu (right of the window) follows the window at once: drawn again when the
//protocol or on / off changed (force: always), only on the CTRL page with the decoder buttons (not spectrum / Bode)
static uint8 decw_btn_proto = 0xFF, decw_btn_on = 0xFF;

static void decw_ctrl_button(uint32 force)
{
  if((scopesettings.rightmenustate != 1) || spectrum_is_active() || bode_is_active())
    return;

  if(!force && (decw_btn_proto == scope_dec_proto) && (decw_btn_on == scope_i2c_enabled))
    return;

  decw_btn_proto = scope_dec_proto;
  decw_btn_on    = scope_i2c_enabled;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  scope_right_decoder_button(0);
}

void scope_i2c_settings_window(void)
{
  int32  x, y, c, list;
  uint32 thr_step, thr_rep = 0;     //v1.01d6: a threshold step made now, the repeats of the held button

  tp_i2c_wait_for_touch_release();

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(I2CW_X, I2CW_Y, I2CW_W + 1, I2CW_H + 1);

  i2cw_draw();
  decw_ctrl_button(1);     //v1.01f7: the Decode button of CTRL as set now (not pressed) while the window is open

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    list = 0;
    thr_step = 0;     //v1.01d6

    //Outside: close
    if((x < I2CW_X) || (x > (I2CW_X + I2CW_W)) || (y < I2CW_Y) || (y > (I2CW_Y + I2CW_H)))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    if(i2cw_in(x, y, DECW_PX, 6, DECW_PW))
      scope_i2c_enabled ^= 1;
    else if(i2cw_in(x, y, DECW_LIVE_X, 6, DECW_Q))     //v1.01d1
      dec_live ^= 1;
    else if(i2cw_in(x, y, DECW_SWX, 6, DECW_PW))
      scope_dec_swap ^= 1;
    else if((scope_dec_proto == DEC_CAN) && i2cw_in(x, y, DECW_CANLINE_X, 6, DECW_PW))     //v1.01c8: RX / TX or CAN_H
      scope_can_inv ^= 1;
    else if((scope_dec_proto == DEC_IR) && i2cw_in(x, y, DECW_CANLINE_X, 6, DECW_PW))      //v1.01d8: Names
      scope_ir_names ^= 1;
    else if((scope_dec_proto == DEC_DMX) && i2cw_in(x, y, DECW_CANLINE_X, 6, DECW_PW))     //v1.01c9: Norm / Inv
      scope_dmx_inv ^= 1;
    else if(x >= (I2CW_X + DECW_PX))
    {
      //The protocol column
      for(c = 0; c < DEC_PROTOS; c++)
        if(i2cw_in(x, y, DECW_PX, decw_proto_y[c], DECW_PW))
          scope_dec_proto = (uint8)c;
    }
    else if(i2cw_in(x, y, DECW_BX, DECW_THR_Y, DECW_HALF))              scope_i2c_thr_auto = 1;
    else if(i2cw_in(x, y, DECW_BE - DECW_HALF, DECW_THR_Y, DECW_HALF))  scope_i2c_thr_auto = 0;
    //v1.01e4: List / Close: the whole bottom strip under the Probes frame (from 6 px above the buttons to the window's
    //edge), split in the gap between them; they reacted only on the exact place
    else if((y >= (I2CW_Y + DECW_LIST_Y - 6)) && (x < (I2CW_X + DECW_GP_X)) && (x < (I2CW_X + DECW_CLOSE_X - 4)))  list = 1;
    else if((y >= (I2CW_Y + DECW_LIST_Y - 6)) && (x < (I2CW_X + DECW_GP_X)))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }
    //v1.01d2: LIN: the second row is the file of \chips\lin (a list to choose from)
    else if((scope_dec_proto == DEC_LIN) && (y >= (I2CW_Y + DECW_CH_Y + 44)) && (y < (I2CW_Y + DECW_CH_Y + 78)))
    {
      if(i2cw_in(x, y, DECW_BX, DECW_CH_Y + 44, DECW_BE - DECW_BX))
      {
        if(xc_loaded != XC_LIN)
          xc_load(XC_LIN);

#if 0     //v1.01d7: the window with the tabs over the decoder window
        tp_i2c_wait_for_touch_release();
        c = dec_pick(160, 40, 480, 9, "LIN chip / configuration", xc_n + xc_first(XC_LIN), xc_choice_name, scope_lin_chip);

        if(c >= 0)
        {
          scope_lin_chip = (uint8)c;
          xc_keep(XC_LIN);
        }
#endif
        lin_chip_pick(I2CW_X, I2CW_Y, I2CW_W, I2CW_H);
      }
    }
    //v1.01d2: WS2812 has one line: the second channel row is empty
    //else if((scope_dec_proto == DEC_WS) && (y >= (I2CW_Y + DECW_CH_Y + 44)) && (y < (I2CW_Y + DECW_CH_Y + 78)))
    else if(((scope_dec_proto == DEC_WS) || (scope_dec_proto == DEC_IR)) && (y >= (I2CW_Y + DECW_CH_Y + 44)) && (y < (I2CW_Y + DECW_CH_Y + 78)))     //v1.01d7: + IR
    {
      //v1.01d8: IR: the remote control (the window with the tabs over the decoder window)
      if((scope_dec_proto == DEC_IR) && i2cw_in(x, y, DECW_BX, DECW_CH_Y + 44, DECW_BE - DECW_BX))
        i2cw_ir_pick();
    }
    //v1.01c9: CAN: the second row is the FD data rate (< frame > Auto as the bit rate)
    else if((scope_dec_proto == DEC_CAN) && (y >= (I2CW_Y + DECW_CH_Y + 44)) && (y < (I2CW_Y + DECW_CH_Y + 78)))
    {
      if(i2cw_in(x, y, DECW_BX, DECW_CH_Y + 44, 44) && (scope_can_dbaud > 0))                                 scope_can_dbaud--;
      else if(i2cw_in(x, y, DECW_BAUD_RX(0), DECW_CH_Y + 44, 44) && (scope_can_dbaud < (CAN_DBAUDS - 1)))  scope_can_dbaud++;
      else if(i2cw_in(x, y, DECW_AUTO_X, DECW_CH_Y + 44, DECW_AUTO_W))
      {
        //The shortest pulse of the record (a data bit of an FD frame with BRS), the nearest rate of the list
        c = dec_nearest_baud(can_dbauds, CAN_DBAUDS);
        if(c >= 0) scope_can_dbaud = (uint8)c;
      }
      else if(i2cw_in(x, y, DECW_BAUD_X(0), DECW_CH_Y + 44, DECW_BAUD_W(0)))
      {
        c = dec_pick(I2CW_X + DECW_BX, I2CW_Y + 50, 200, CAN_DBAUDS, "CAN FD data rate", CAN_DBAUDS, dec_can_dbaud_name, scope_can_dbaud);
        if(c >= 0) scope_can_dbaud = (uint8)c;
      }
    }
    else if((y >= (I2CW_Y + DECW_CH_Y)) && (y < (I2CW_Y + DECW_CH_Y + 78)))
    {
      if(!scope_i2c_thr_auto)
      {
        for(c = 0; c < 2; c++)
        {
#if 0     //v1.01c9: CAN has only the channel of its line in the first row
          if(i2cw_in(x, y, DECW_BX, DECW_CH_Y + (c * 44), 44) && (scope_i2c_thr_mv[c] > -20000))
            scope_i2c_thr_mv[c] -= 50;
          else if(i2cw_in(x, y, DECW_BE - 44, DECW_CH_Y + (c * 44), 44) && (scope_i2c_thr_mv[c] < 30000))
            scope_i2c_thr_mv[c] += 50;
#endif
          //int32 ry = (scope_dec_proto == DEC_CAN) ? DECW_CH_Y : (DECW_CH_Y + ((int32)c * 44));
          int32 ry = DECW_ONE_LINE(scope_dec_proto) ? DECW_CH_Y : (DECW_CH_Y + ((int32)c * 44));     //v1.01d2

          //if((scope_dec_proto == DEC_CAN) && (c != scope_dec_swap))
          if(DECW_ONE_LINE(scope_dec_proto) && (c != scope_dec_swap))     //v1.01d2
            continue;

#if 0     //v1.01d6: held down it repeats, below
          if(i2cw_in(x, y, DECW_BX, ry, 44) && (scope_i2c_thr_mv[c] > -20000))
            scope_i2c_thr_mv[c] -= 50;
          else if(i2cw_in(x, y, DECW_BE - 44, ry, 44) && (scope_i2c_thr_mv[c] < 30000))
            scope_i2c_thr_mv[c] += 50;
#endif
          //v1.01d6: 50 mV a step, 250 mV after 20 repeats of a held button
          if(i2cw_in(x, y, DECW_BX, ry, 44) && (scope_i2c_thr_mv[c] > -20000))
          {
            scope_i2c_thr_mv[c] -= (thr_rep > 20) ? 250 : 50;
            if(scope_i2c_thr_mv[c] < -20000) scope_i2c_thr_mv[c] = -20000;
            thr_step = 1;
          }
          else if(i2cw_in(x, y, DECW_BE - 44, ry, 44) && (scope_i2c_thr_mv[c] < 30000))
          {
            scope_i2c_thr_mv[c] += (thr_rep > 20) ? 250 : 50;
            if(scope_i2c_thr_mv[c] > 30000) scope_i2c_thr_mv[c] = 30000;
            thr_step = 1;
          }
        }
      }
    }
    else if(scope_dec_proto == DEC_UART)
    {
      if(i2cw_in(x, y, DECW_BX, DECW_A_Y, 44) && (scope_uart_baud > 0))                          scope_uart_baud--;
      else if(i2cw_in(x, y, DECW_BAUD_RX(0), DECW_A_Y, 44) && (scope_uart_baud < (UART_BAUDS - 1)))  scope_uart_baud++;     //v1.01b8
      else if(i2cw_in(x, y, DECW_AUTO_X, DECW_A_Y, DECW_AUTO_W))
      {
        //v1.01b8: the rate measured from the record, the nearest of the list
        c = dec_nearest_baud(uart_bauds, UART_BAUDS);
        if(c >= 0) scope_uart_baud = (uint8)c;
      }
      else if(i2cw_in(x, y, DECW_BAUD_X(0), DECW_A_Y, DECW_BAUD_W(0)))     //v1.01b5: the frame of the rate
      {
        //v1.01b4: the list of the rates
        c = dec_pick(I2CW_X + DECW_BX, I2CW_Y + 50, 200, 9, "Baud rate", UART_BAUDS, dec_uart_baud_name, scope_uart_baud);
        if(c >= 0) scope_uart_baud = (uint8)c;
      }
      else if(i2cw_in(x, y, DECW_BX, DECW_B_Y, DECW_Q))       scope_uart_7bit ^= 1;
      else if(i2cw_in(x, y, DECW_BX + 66, DECW_B_Y, DECW_Q))  scope_uart_parity = (scope_uart_parity + 1) % 3;
      else if(i2cw_in(x, y, DECW_BX + 132, DECW_B_Y, DECW_Q)) scope_uart_stop2 ^= 1;
      else if(i2cw_in(x, y, DECW_BX + 198, DECW_B_Y, DECW_Q)) scope_uart_inv ^= 1;
      else i2cw_hexdec_touch(x, y, DECW_C_Y);
    }
    else if(scope_dec_proto == DEC_LIN)
    {
      if(i2cw_in(x, y, DECW_BX, DECW_A_Y, 44) && (scope_lin_baud > 0))                          scope_lin_baud--;
      else if(i2cw_in(x, y, DECW_BAUD_RX(1), DECW_A_Y, 44) && (scope_lin_baud < (LIN_BAUDS - 1)))  scope_lin_baud++;     //v1.01b8
      else if(i2cw_in(x, y, DECW_AUTO_X, DECW_A_Y, DECW_AUTO_W))
      {
        //v1.01b8: the rate measured from the record, the nearest of the list
        c = dec_nearest_baud(lin_bauds, LIN_BAUDS);
        if(c >= 0) scope_lin_baud = (uint8)c;
      }
      else if(i2cw_in(x, y, DECW_BAUD_X(1), DECW_A_Y, DECW_BAUD_W(1)))     //v1.01b5: the frame of the rate
      {
        //v1.01b4: the list of the rates
        c = dec_pick(I2CW_X + DECW_BX, I2CW_Y + 50, 200, 7, "Baud rate", LIN_BAUDS, dec_lin_baud_name, scope_lin_baud);
        if(c >= 0) scope_lin_baud = (uint8)c;
      }
      else if((y >= (I2CW_Y + DECW_B_Y)) && (y < (I2CW_Y + DECW_B_Y + 34)) && (x >= (I2CW_X + DECW_BX)) && (x < (I2CW_X + DECW_BX + 264)))
        scope_lin_ver = (uint8)(((x - (I2CW_X + DECW_BX)) / 88) % 3);     //v1.01b4
      else i2cw_hexdec_touch(x, y, DECW_C_Y);
    }
    else if(scope_dec_proto == DEC_SPI)
    {
      for(c = 0; c < 4; c++)
        if(i2cw_in(x, y, DECW_BX + (c * 66), DECW_A_Y, DECW_Q))
          scope_spi_mode = (uint8)c;

      if(i2cw_in(x, y, DECW_BX, DECW_B_Y, DECW_Q))            scope_spi_lsb = 0;
      else if(i2cw_in(x, y, DECW_BX + 66, DECW_B_Y, DECW_Q))  scope_spi_lsb = 1;
      else if(i2cw_in(x, y, DECW_BX + 132, DECW_B_Y, DECW_Q)) scope_spi_16 = 0;
      else if(i2cw_in(x, y, DECW_BX + 198, DECW_B_Y, DECW_Q)) scope_spi_16 = 1;
      else i2cw_hexdec_touch(x, y, DECW_C_Y);
    }
    else if(scope_dec_proto == DEC_1WIRE)
    {
      if(i2cw_in(x, y, DECW_BX, DECW_A_Y, DECW_HALF))                   scope_ow_overdrive = 0;
      else if(i2cw_in(x, y, DECW_BE - DECW_HALF, DECW_A_Y, DECW_HALF))  scope_ow_overdrive = 1;
      else i2cw_hexdec_touch(x, y, DECW_B_Y);
    }
    else if(scope_dec_proto == DEC_CAN)
    {
      //v1.01c3: no CAN settings yet
      //v1.01c8: the bit rate (as LIN), the values, the trigger
      if(i2cw_in(x, y, DECW_BX, DECW_A_Y, 44) && (scope_can_baud > 0))                               scope_can_baud--;
      else if(i2cw_in(x, y, DECW_BAUD_RX(0), DECW_A_Y, 44) && (scope_can_baud < (CAN_BAUDS - 1)))  scope_can_baud++;
      else if(i2cw_in(x, y, DECW_AUTO_X, DECW_A_Y, DECW_AUTO_W))
      {
        //The rate measured from the record, the nearest of the list
        c = dec_nearest_baud(can_bauds, CAN_BAUDS);
        if(c >= 0) scope_can_baud = (uint8)c;
      }
      else if(i2cw_in(x, y, DECW_BAUD_X(0), DECW_A_Y, DECW_BAUD_W(0)))
      {
        c = dec_pick(I2CW_X + DECW_BX, I2CW_Y + 50, 200, 9, "CAN bit rate", CAN_BAUDS, dec_can_baud_name, scope_can_baud);
        if(c >= 0) scope_can_baud = (uint8)c;
      }
      else if(i2cw_in(x, y, DECW_BX, DECW_C_Y, 84))       scope_can_trig = 0;
      else if(i2cw_in(x, y, DECW_BX + 88, DECW_C_Y, 84))  scope_can_trig = 1;
      else if(i2cw_in(x, y, DECW_BX + 176, DECW_C_Y, 84))
      {
        if(can_trig_pick() || (scope_can_trig == 2))
          scope_can_trig = 2;
      }
      else i2cw_hexdec_touch(x, y, DECW_B_Y);
    }
    else if(scope_dec_proto == DEC_DMX)     //v1.01c9: only the values (rate fixed)
      i2cw_hexdec_touch(x, y, DECW_B_Y);
    else if(scope_dec_proto == DEC_IR)      //v1.01d7: the protocol from the list, the values
    {
      //if(i2cw_in(x, y, DECW_BX, DECW_A_Y, DECW_BE - DECW_BX))
      //{
      //  c = dec_pick(I2CW_X + 80, I2CW_Y + 40, 320, IR_CHOICES, "IR protocol", IR_CHOICES, ir_choice_name, scope_ir_proto);
      //  if(c >= 0) scope_ir_proto = (uint8)c;
      //}
      //v1.01d8: the protocol window, the trigger (Off, address, key)
      if(i2cw_in(x, y, DECW_BX, DECW_A_Y, DECW_BE - DECW_BX))
        i2cw_ir_pick();     //v1.01d8: the window of the protocol and the remote
      else if(i2cw_in(x, y, DECW_BX, DECW_C_Y, 84))
        scope_ir_trig = 0;
      else if(i2cw_in(x, y, DECW_BX + 88, DECW_C_Y, 84))
      {
        if(!ir_trig_pick(0) && (scope_ir_trig_proto >= 2))
          scope_ir_trig = 1;
      }
      else if(i2cw_in(x, y, DECW_BX + 176, DECW_C_Y, 84))
      {
        if(!ir_trig_pick(1) && (scope_ir_trig_proto >= 2))
          scope_ir_trig = 2;
      }
      else
        i2cw_hexdec_touch(x, y, DECW_B_Y);
    }
    else if(scope_dec_proto == DEC_WS)      //v1.01d2: the order of the colours, the values
    {
      if((y >= (I2CW_Y + DECW_A_Y)) && (y < (I2CW_Y + DECW_A_Y + 34)) && (x >= (I2CW_X + DECW_BX)) && (x < (I2CW_X + DECW_BX + (WS_ORDERS * 88))))
        scope_ws_order = (uint8)(((x - (I2CW_X + DECW_BX)) / 88) % WS_ORDERS);
      else
        i2cw_hexdec_touch(x, y, DECW_B_Y);
    }
    else
    {
      if(i2cw_in(x, y, DECW_BX, DECW_A_Y, DECW_HALF))                   scope_i2c_addr10 = 0;
      else if(i2cw_in(x, y, DECW_BE - DECW_HALF, DECW_A_Y, DECW_HALF))  scope_i2c_addr10 = 1;
      else if(i2cw_in(x, y, DECW_BX, DECW_C_Y, 84))                     scope_dec_trig = 0;     //v1.01b8: the trigger
      else if(i2cw_in(x, y, DECW_BX + 88, DECW_C_Y, 84))                scope_dec_trig = 1;
      else if(i2cw_in(x, y, DECW_BX + 176, DECW_C_Y, 84))
      {
        //The address from the list (0x00 .. 0x7F)
        c = dec_pick(I2CW_X + DECW_BX, I2CW_Y + 50, 200, 9, "Trigger address", 128, dec_addr_name, scope_dec_trig_addr);

        if(c >= 0)
          scope_dec_trig_addr = (uint8)c;

        if((c >= 0) || (scope_dec_trig == 2))
          scope_dec_trig = 2;
      }
      else i2cw_hexdec_touch(x, y, DECW_B_Y);
    }

    if(list)
    {
      scope_i2c_list();

      //v1.01b6: a row of the List moved the trace: the window closes, the trace is drawn again
      if(dec_list_jumped)
        break;

      i2cw_draw();
      decw_ctrl_button(0);     //v1.01f7
      continue;
    }

    i2cw_draw();
    decw_ctrl_button(0);     //v1.01f7: the protocol or on / off changed: the Decode button of CTRL at once

    //v1.01d6: a held threshold button: again after 400 ms, then every 80 ms
    if(thr_step)
    {
      if(i2cw_still_held(thr_rep ? 80 : 400))
        thr_rep++;
      else
        thr_rep = 0;

      continue;
    }

    thr_rep = 0;
    tp_i2c_wait_for_touch_release();
  }

  display_set_source_buffer(displaybuffer3);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(I2CW_X, I2CW_Y, I2CW_W + 1, I2CW_H + 1);

  if(dec_list_jumped)
  {
    dec_list_jumped = 0;
    scope_display_trace_data();
  }
}

//v1.01b1: UART / SPI settings in one word: bits 1..0 protocol, 2 UART 7 bit, 4..3 parity, 5 2 stop bits, 6 inverted,
//8..7 SPI mode, 9 LSB first, 10 16 bit; and the baud rate index
uint16 scope_dec_settings_word(void)
{
  //v1.01b2: bit 11 the third bit of the protocol, 12 Swap, 13 1-Wire overdrive
  return((uint16)((scope_dec_proto & 3) | (scope_uart_7bit ? 4 : 0) | ((scope_uart_parity % 3) << 3) | (scope_uart_stop2 ? 0x20 : 0) |
                  (scope_uart_inv ? 0x40 : 0) | ((scope_spi_mode & 3) << 7) | (scope_spi_lsb ? 0x200 : 0) | (scope_spi_16 ? 0x400 : 0) |
                  ((scope_dec_proto & 4) ? 0x800 : 0) | (scope_dec_swap ? 0x1000 : 0) | (scope_ow_overdrive ? 0x2000 : 0) |
                  ((scope_lin_ver % 3) << 14)));     //v1.01b4: bits 15..14 the LIN version
}

uint16 scope_dec_baud_index(void)
{
  return(scope_uart_baud);
}

void scope_dec_settings_set(uint16 w, uint16 baud)
{
  //scope_dec_proto   = (uint8)((w & 3) % 3);
  scope_dec_proto    = (uint8)(((w & 3) | ((w & 0x800) ? 4 : 0)) % DEC_PROTOS);     //v1.01b2
  scope_dec_swap     = (w & 0x1000) ? 1 : 0;
  scope_ow_overdrive = (w & 0x2000) ? 1 : 0;
  scope_lin_ver      = (uint8)(((w >> 14) & 3) % 3);     //v1.01b4
  scope_uart_7bit   = (w & 4) ? 1 : 0;
  scope_uart_parity = (uint8)(((w >> 3) & 3) % 3);
  scope_uart_stop2  = (w & 0x20) ? 1 : 0;
  scope_uart_inv    = (w & 0x40) ? 1 : 0;
  scope_spi_mode    = (uint8)((w >> 7) & 3);
  scope_spi_lsb     = (w & 0x200) ? 1 : 0;
  scope_spi_16      = (w & 0x400) ? 1 : 0;
  scope_uart_baud   = (baud < UART_BAUDS) ? (uint8)baud : 5;
}

//v1.01b4: the colour of the chosen protocol (the Decoder button of CTRL)
uint32 scope_dec_color(void)
{
  return(dec_colors[scope_dec_proto % DEC_PROTOS]);
}

//v1.01b1: the protocol's name for the channel menu
const char *scope_dec_name(void)
{
  //return((scope_dec_proto == DEC_UART) ? "UART" : (scope_dec_proto == DEC_SPI) ? "SPI" : "I2C");
  return(dec_names[scope_dec_proto % DEC_PROTOS]);     //v1.01b2
}

//v1.01b2: the protocol at start for Settings: "Last" or its name; the next one on a tap
const char *scope_dec_start_name(void)
{
  return(scope_dec_start_proto ? dec_names[(scope_dec_start_proto - 1) % DEC_PROTOS] : "Last");
}

void scope_dec_start_next(void)
{
  scope_dec_start_proto = (scope_dec_start_proto + 1) % (DEC_PROTOS + 1);
}

//v1.01b2: the start settings and the LIN baud rate in one word: bit 0 on at start, 3..1 protocol at start, 4 Auto
//threshold at start, 11..8 LIN baud index + 1 (0 in older settings: 19200)
uint16 scope_dec_start_word(void)
{
  return((uint16)((scope_dec_start_on ? 1 : 0) | ((scope_dec_start_proto & 7) << 1) | (scope_dec_start_auto ? 0x10 : 0) |
                  (scope_dec_btn_on ? 0x20 : 0) |     //v1.01b6: bit 5
                  (((scope_lin_baud % LIN_BAUDS) + 1) << 8)));
}

//After the decoder settings are loaded: the start settings applied
void scope_dec_start_set(uint16 w)
{
  uint32 lb = (w >> 8) & 15;

  scope_dec_start_on    = (w & 1) ? 1 : 0;
  scope_dec_start_proto = (uint8)(((w >> 1) & 7) % (DEC_PROTOS + 1));
  scope_dec_start_auto  = (w & 0x10) ? 1 : 0;
  scope_dec_btn_on      = (w & 0x20) ? 1 : 0;     //v1.01b6
  scope_lin_baud        = (lb && (lb <= LIN_BAUDS)) ? (uint8)(lb - 1) : 5;

  scope_i2c_enabled = scope_dec_start_on;

  if(scope_dec_start_proto)
    scope_dec_proto = scope_dec_start_proto - 1;

  if(scope_dec_start_auto)
    scope_i2c_thr_auto = 1;
}

//v1.01a3: the decoder settings in one settings word (bit 0 on, 1 manual threshold, 2 10 bit, 3 decimal) and the two
//thresholds in mV (0 = default 1650 mV)
uint16 scope_i2c_settings_word(void)
{
  //v1.01a5: bits 5..4 the list's address format, 7..6 its data format
  return((uint16)((scope_i2c_enabled ? 1 : 0) | (scope_i2c_thr_auto ? 0 : 2) | (scope_i2c_addr10 ? 4 : 0) | (scope_i2c_dec ? 8 : 0) |
                  ((scope_i2c_fmt_addr % 3) << 4) | ((scope_i2c_fmt_data % 3) << 6) | ((scope_i2c_chip & 63) << 8)));     //v1.01b0: 6 bits     //v1.01a7: bits 10..8 the chip (v1.01a8: 12..8, 0 Auto, 1 Off, 2.. the chips in name order)
}

void scope_i2c_settings_set(uint16 w, uint16 sda, uint16 scl)
{
  scope_i2c_enabled  = (w & 1) ? 1 : 0;
  scope_i2c_thr_auto = (w & 2) ? 0 : 1;
  scope_i2c_addr10   = (w & 4) ? 1 : 0;
  scope_i2c_dec      = (w & 8) ? 1 : 0;
  scope_i2c_fmt_addr = ((w >> 4) & 3) % 3;     //v1.01a5
  scope_i2c_fmt_data = ((w >> 6) & 3) % 3;
  scope_i2c_chip     = (uint8)((w >> 8) & 63);     //v1.01b0: 6 bits     //v1.01a7 (v1.01a8: checked against the chips when they are loaded)
  scope_i2c_thr_mv[0] = sda ? (int32)(int16)sda : 1650;
  scope_i2c_thr_mv[1] = scl ? (int32)(int16)scl : 1650;
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d0: all decoder settings in their own SD sector (DECODER_SETTINGS_SECTOR 711, map in decoder.h): one field per
//word, checksum of the words 2..255 in 0 / 1 (as the scope settings of sector 709), magic 'DE' and the sector version in
//2 / 3. Loaded at the start after the scope settings; a read error, a wrong magic, version or checksum gives the
//decoder defaults and the sector is written with them at once (no taking over of the old words of sector 709). Saved
//with the scope settings (power off) and when the settings page closes.

static uint16 dec_sector[256];
static uint8  dec_sector_loaded = 0;     //sector 711 read (or made new) at the start: only then it is written

//A SHORT name (8 characters) into / from 4 words
static void dec_short_to(uint16 *p, const char *s)
{
  uint32 i;

  for(i = 0; i < 4; i++)
    p[i] = (uint16)((uint8)s[i * 2] | ((uint8)s[(i * 2) + 1] << 8));
}

static void dec_short_from(char *s, const uint16 *p)
{
  uint32 i;

  for(i = 0; i < 4; i++)
  {
    s[i * 2]       = (char)(p[i] & 0xFF);
    s[(i * 2) + 1] = (char)(p[i] >> 8);
  }

  s[7] = 0;
}

static void dec_sector_checksum(uint16 *b)
{
  uint32 i, sum = 0;

  for(i = 2; i < 256; i++)
    sum += b[i];

  b[0] = (uint16)(sum >> 16);
  b[1] = (uint16)sum;
}

static uint32 dec_sector_valid(const uint16 *b)
{
  uint32 i, sum = 0;

  for(i = 2; i < 256; i++)
    sum += b[i];

  return((b[0] == (uint16)(sum >> 16)) && (b[1] == (uint16)sum) && (b[2] == DEC_SECTOR_MAGIC) && (b[3] == DEC_SECTOR_VERSION));
}

//The decoder settings into a sector buffer (all other words 0)
void scope_dec_sector_fill(uint16 *b)
{
  uint32 i;

  for(i = 0; i < 256; i++)
    b[i] = 0;

  b[2] = DEC_SECTOR_MAGIC;
  b[3] = DEC_SECTOR_VERSION;

  //Common
  b[DS_ENABLED]     = scope_i2c_enabled;
  b[DS_PROTO]       = scope_dec_proto;
  b[DS_START_ON]    = scope_dec_start_on;
  b[DS_START_PROTO] = scope_dec_start_proto;
  b[DS_START_AUTO]  = scope_dec_start_auto;
  b[DS_THR_AUTO]    = scope_i2c_thr_auto;
  b[DS_THR_CH1]     = (uint16)scope_i2c_thr_mv[0];
  b[DS_THR_CH2]     = (uint16)scope_i2c_thr_mv[1];
  b[DS_SWAP]        = scope_dec_swap;
  b[DS_FMT_ADDR]    = scope_i2c_fmt_addr;
  b[DS_FMT_DATA]    = scope_i2c_fmt_data;
  b[DS_FLAGS]       = (uint16)((scope_dec_hex0x ? DS_FL_HEX0X : 0) | (scope_dec_btn_on ? DS_FL_BTN_ON : 0));

  //I2C
  b[DS_I2C_ADDR10]  = scope_i2c_addr10;
  b[DS_I2C_CHIP]    = scope_i2c_chip;
  dec_short_to(&b[DS_I2C_SHORT], i2cd_chosen);
  b[DS_I2C_TRIG]    = scope_dec_trig;
  b[DS_I2C_TRIGADR] = scope_dec_trig_addr;

  //UART
  b[DS_UART_BAUD]   = scope_uart_baud;
  b[DS_UART_7BIT]   = scope_uart_7bit;
  b[DS_UART_PARITY] = scope_uart_parity;
  b[DS_UART_STOP2]  = scope_uart_stop2;
  b[DS_UART_INV]    = scope_uart_inv;
  b[DS_UART_VIEW]   = scope_uart_view;     //v1.01e0

  //SPI
  b[DS_SPI_MODE]    = scope_spi_mode;
  b[DS_SPI_LSB]     = scope_spi_lsb;
  b[DS_SPI_16]      = scope_spi_16;
  b[DS_SPI_CHIP]    = scope_spi_chip;
  dec_short_to(&b[DS_SPI_SHORT], xc_chosen[XC_SPI]);

  //1-Wire
  b[DS_OW_OVERDRV]  = scope_ow_overdrive;
  b[DS_OW_CHIP]     = scope_ow_chip;
  dec_short_to(&b[DS_OW_SHORT], xc_chosen[XC_OW]);

  //LIN
  b[DS_LIN_BAUD]    = scope_lin_baud;
  b[DS_LIN_VER]     = scope_lin_ver;
  b[DS_LIN_CHIP]    = scope_lin_chip;     //v1.01d2: the file of \chips\lin (AR6000 ...)
  b[DS_LIN_MAP]     = 1;                  //v1.01d7: 0 Auto, 1 Off, 2.. a file
  dec_short_to(&b[DS_LIN_SHORT], xc_chosen[XC_LIN]);

  //v1.01d2: WS2812
  b[DS_WS_ORDER]    = scope_ws_order;

  //v1.01e0: the case of the name keyboard
  b[DS_KB_CASE]     = scope_kb_case;

  //v1.01e8: the calibrations' service
  b[DS_CAL_COUNT]   = cal_count;
  b[DS_ADC_DIRTY]   = adc_dirty;
  {
    uint32 k;

    for(k = 0; k < 8; k++)
      b[DS_DEV_NAME + k] = (uint16)((uint8)dev_name[k * 2] | ((uint8)dev_name[(k * 2) + 1] << 8));
  }

  //v1.01d7: IR
  b[DS_IR_PROTO]    = scope_ir_proto;
  //v1.01d8: the protocol and remote files by name, key names, the trigger
  ir_keep();
  dec_short_to(&b[DS_IR_PNAME], ir_proto_chosen);
  b[DS_IR_REM]      = scope_ir_rem;
  dec_short_to(&b[DS_IR_RNAME], ir_rem_chosen);
  b[DS_IR_NAMES]    = scope_ir_names;
  b[DS_IR_TRIG]     = scope_ir_trig;
  b[DS_IR_TRIGP]    = scope_ir_trig_proto;
  b[DS_IR_TRIGA]    = scope_ir_trig_addr;
  b[DS_IR_TRIGC]    = scope_ir_trig_cmd;

  //CAN / CAN FD
  b[DS_CAN_BAUD]    = scope_can_baud;
  b[DS_CAN_DBAUD]   = scope_can_dbaud;
  b[DS_CAN_INV]     = scope_can_inv;
  b[DS_CAN_TRIG]    = scope_can_trig;
  b[DS_CAN_TRIGLO]  = (uint16)(scope_can_trig_id & 0xFFFF);
  b[DS_CAN_TRIGHI]  = (uint16)((scope_can_trig_id >> 16) & 0x1FFF);
  b[DS_CAN_TRIGEXT] = (scope_can_trig_id & 0x80000000) ? 1 : 0;
  b[DS_CAN_CHIP]    = scope_can_chip;
  dec_short_to(&b[DS_CAN_SHORT], xc_chosen[XC_CAN]);

  //DMX
  b[DS_DMX_INV]     = scope_dmx_inv;
  b[DS_DMX_CHIP]    = scope_dmx_chip;
  dec_short_to(&b[DS_DMX_SHORT], xc_chosen[XC_DMX]);

  //v1.01d1: Live / Watch
  b[DS_LIVE]        = dec_live;
  b[DS_WATCH]       = dec_watch_view;

  dec_sector_checksum(b);
}

//A chip choice from its index and SHORT name: an index of a file without a name is Off / Auto (0); the List finds the
//file by its name again (i2c_chip_name_find / xc_load)
static uint8 dec_choice(uint32 idx, uint32 first, const char *name)
{
  if(idx > 63)
    return(0);

  if((idx >= first) && !name[0])
    return(0);

  return((uint8)idx);
}

//The decoder defaults (as at the start of the firmware)
void scope_dec_defaults(void)
{
  scope_i2c_enabled     = 0;
  scope_dec_proto       = DEC_I2C;
  scope_dec_start_on    = 0;
  scope_dec_start_proto = 0;
  scope_dec_start_auto  = 0;
  scope_i2c_thr_auto    = 1;
  scope_i2c_thr_mv[0]   = 1650;
  scope_i2c_thr_mv[1]   = 1650;
  scope_dec_swap        = 0;
  scope_i2c_fmt_addr    = 0;
  scope_i2c_fmt_data    = 0;
  scope_i2c_dec         = 0;
  scope_dec_hex0x       = 1;
  scope_dec_btn_on      = 0;
  scope_i2c_addr10      = 0;
  scope_i2c_chip        = 0;
  scope_dec_trig        = 0;
  scope_dec_trig_addr   = 0x68;
  scope_uart_baud       = 5;
  scope_uart_7bit       = 0;
  scope_uart_parity     = 0;
  scope_uart_stop2      = 0;
  scope_uart_inv        = 0;
  scope_uart_view       = 0;     //v1.01e0
  scope_spi_mode        = 0;
  scope_spi_lsb         = 0;
  scope_spi_16          = 0;
  scope_spi_chip        = 0;
  scope_ow_overdrive    = 0;
  scope_ow_chip         = 0;
  scope_lin_baud        = 5;
  scope_lin_ver         = 0;
  scope_lin_chip        = 0;     //v1.01d2
  scope_ws_order        = 0;
  scope_ir_proto        = IRP_AUTO;     //v1.01d7
  scope_kb_case         = 0;            //v1.01e0: Abc
  cal_count             = 0;            //v1.01e8
  adc_dirty             = 0;
  memset(dev_name, 0, sizeof(dev_name));
  scope_ir_rem          = 0;            //v1.01d8
  scope_ir_names        = 0;
  scope_ir_trig         = 0;
  scope_ir_trig_proto   = 2;
  scope_ir_trig_addr    = 0;
  scope_ir_trig_cmd     = 0;
  memset(ir_proto_chosen, 0, sizeof(ir_proto_chosen));
  memset(ir_rem_chosen, 0, sizeof(ir_rem_chosen));
  scope_can_baud        = 7;
  scope_can_dbaud       = 1;
  scope_can_inv         = 0;
  scope_can_trig        = 0;
  scope_can_trig_id     = 0x7DF;
  scope_can_chip        = 0;
  scope_dmx_inv         = 0;
  scope_dmx_chip        = 0;
  dec_live              = 0;     //v1.01d1
  dec_watch_view        = 0;

  memset(i2cd_chosen, 0, sizeof(i2cd_chosen));
  memset(xc_chosen, 0, sizeof(xc_chosen));
}

//The decoder settings from a sector buffer: 1 when it was valid (else nothing changed)
uint32 scope_dec_sector_take(const uint16 *b)
{
  if(!dec_sector_valid(b))
    return(0);

  //Common (the start settings applied at the end, as scope_dec_start_set did)
  scope_i2c_enabled     = b[DS_ENABLED] ? 1 : 0;
  scope_dec_proto       = (uint8)(b[DS_PROTO] % DEC_PROTOS);
  scope_dec_start_on    = b[DS_START_ON] ? 1 : 0;
  scope_dec_start_proto = (uint8)(b[DS_START_PROTO] % (DEC_PROTOS + 1));
  scope_dec_start_auto  = b[DS_START_AUTO] ? 1 : 0;
  scope_i2c_thr_auto    = b[DS_THR_AUTO] ? 1 : 0;
  scope_i2c_thr_mv[0]   = (int32)(int16)b[DS_THR_CH1];
  scope_i2c_thr_mv[1]   = (int32)(int16)b[DS_THR_CH2];
  scope_dec_swap        = b[DS_SWAP] ? 1 : 0;
  scope_i2c_fmt_addr    = (uint8)(b[DS_FMT_ADDR] % 3);
  scope_i2c_fmt_data    = (uint8)(b[DS_FMT_DATA] % 3);
  scope_i2c_dec         = (scope_i2c_fmt_data == 1);
  scope_dec_hex0x       = (b[DS_FLAGS] & DS_FL_HEX0X) ? 1 : 0;
  scope_dec_btn_on      = (b[DS_FLAGS] & DS_FL_BTN_ON) ? 1 : 0;

  //I2C
  dec_short_from(i2cd_chosen, &b[DS_I2C_SHORT]);
  scope_i2c_addr10      = b[DS_I2C_ADDR10] ? 1 : 0;
  scope_i2c_chip        = dec_choice(b[DS_I2C_CHIP], 2, i2cd_chosen);
  scope_dec_trig        = (uint8)(b[DS_I2C_TRIG] % 3);
  scope_dec_trig_addr   = (uint8)(b[DS_I2C_TRIGADR] & 0x7F);

  //UART
  scope_uart_baud       = (uint8)((b[DS_UART_BAUD] < UART_BAUDS) ? b[DS_UART_BAUD] : 5);
  scope_uart_7bit       = b[DS_UART_7BIT] ? 1 : 0;
  scope_uart_parity     = (uint8)(b[DS_UART_PARITY] % 3);
  scope_uart_stop2      = b[DS_UART_STOP2] ? 1 : 0;
  scope_uart_inv        = b[DS_UART_INV] ? 1 : 0;
  scope_uart_view       = (uint8)(b[DS_UART_VIEW] % 3);     //v1.01e0

  //SPI
  scope_spi_mode        = (uint8)(b[DS_SPI_MODE] & 3);
  scope_spi_lsb         = b[DS_SPI_LSB] ? 1 : 0;
  scope_spi_16          = b[DS_SPI_16] ? 1 : 0;
  dec_short_from(xc_chosen[XC_SPI], &b[DS_SPI_SHORT]);
  scope_spi_chip        = dec_choice(b[DS_SPI_CHIP], 1, xc_chosen[XC_SPI]);

  //1-Wire (0 Auto, 1 Off, 2.. the files)
  scope_ow_overdrive    = b[DS_OW_OVERDRV] ? 1 : 0;
  dec_short_from(xc_chosen[XC_OW], &b[DS_OW_SHORT]);
  scope_ow_chip         = dec_choice(b[DS_OW_CHIP], 2, xc_chosen[XC_OW]);

  //LIN
  scope_lin_baud        = (uint8)((b[DS_LIN_BAUD] < LIN_BAUDS) ? b[DS_LIN_BAUD] : 5);
  scope_lin_ver         = (uint8)(b[DS_LIN_VER] % 3);
  dec_short_from(xc_chosen[XC_LIN], &b[DS_LIN_SHORT]);     //v1.01d2 (0 in older sectors: Off)
  //scope_lin_chip        = dec_choice(b[DS_LIN_CHIP], 1, xc_chosen[XC_LIN]);
  //v1.01d7: 0 Auto, 1 Off, 2.. a file; an older sector had 0 no file (now Auto: the same Info), 1.. a file
  if(b[DS_LIN_MAP] == 1)
    scope_lin_chip      = dec_choice(b[DS_LIN_CHIP], 2, xc_chosen[XC_LIN]);
  else
    scope_lin_chip      = dec_choice(b[DS_LIN_CHIP] ? (b[DS_LIN_CHIP] + 1) : 0, 2, xc_chosen[XC_LIN]);

  //v1.01d2: WS2812
  scope_ws_order        = (uint8)(b[DS_WS_ORDER] % WS_ORDERS);

  //v1.01e0: the case of the name keyboard (0 in older sectors: Abc)
  scope_kb_case         = (uint8)(b[DS_KB_CASE] % 3);

  //v1.01e8: the calibrations' service
  cal_count             = b[DS_CAL_COUNT];
  adc_dirty             = (uint8)(b[DS_ADC_DIRTY] & 3);
  {
    uint32 k;

    for(k = 0; k < 8; k++)
    {
      dev_name[k * 2]       = (char)(b[DS_DEV_NAME + k] & 0xFF);
      dev_name[(k * 2) + 1] = (char)(b[DS_DEV_NAME + k] >> 8);
    }

    dev_name[16] = 0;
  }

  //v1.01d7: IR (0 in older sectors: Auto)
  //scope_ir_proto        = (uint8)(b[DS_IR_PROTO] % IR_CHOICES);
  //v1.01d8: the files are found again by their names when they are read (a d7 sector: Auto)
  dec_short_from(ir_proto_chosen, &b[DS_IR_PNAME]);
  dec_short_from(ir_rem_chosen, &b[DS_IR_RNAME]);
  scope_ir_proto        = (uint8)((b[DS_IR_PROTO] < 2) ? b[DS_IR_PROTO] : (ir_proto_chosen[0] ? 2 : 0));
  scope_ir_rem          = (uint8)((b[DS_IR_REM] < 2) ? b[DS_IR_REM] : (ir_rem_chosen[0] ? 2 : 0));
  scope_ir_names        = b[DS_IR_NAMES] ? 1 : 0;
  scope_ir_trig         = (uint8)(b[DS_IR_TRIG] % 3);
  scope_ir_trig_proto   = (uint8)b[DS_IR_TRIGP];
  scope_ir_trig_addr    = b[DS_IR_TRIGA];
  scope_ir_trig_cmd     = b[DS_IR_TRIGC];
  ir_files_loaded       = 0;     //read again with these names

  //CAN / CAN FD
  scope_can_baud        = (uint8)((b[DS_CAN_BAUD] < CAN_BAUDS) ? b[DS_CAN_BAUD] : 7);
  scope_can_dbaud       = (uint8)((b[DS_CAN_DBAUD] < CAN_DBAUDS) ? b[DS_CAN_DBAUD] : 1);
  scope_can_inv         = b[DS_CAN_INV] ? 1 : 0;
  scope_can_trig        = (uint8)(b[DS_CAN_TRIG] % 3);
  scope_can_trig_id     = b[DS_CAN_TRIGLO] | ((uint32)(b[DS_CAN_TRIGHI] & 0x1FFF) << 16) | (b[DS_CAN_TRIGEXT] ? 0x80000000 : 0);
  dec_short_from(xc_chosen[XC_CAN], &b[DS_CAN_SHORT]);
  scope_can_chip        = dec_choice(b[DS_CAN_CHIP], 1, xc_chosen[XC_CAN]);

  //DMX
  scope_dmx_inv         = b[DS_DMX_INV] ? 1 : 0;
  dec_short_from(xc_chosen[XC_DMX], &b[DS_DMX_SHORT]);
  scope_dmx_chip        = dec_choice(b[DS_DMX_CHIP], 1, xc_chosen[XC_DMX]);

  //v1.01d1: Live / Watch (0 in a sector of v1.01d0)
  dec_live              = b[DS_LIVE] ? 1 : 0;
  dec_watch_view        = b[DS_WATCH] ? 1 : 0;

  //The start settings (Settings > Measure > Decoder), as scope_dec_start_set
  scope_i2c_enabled = scope_dec_start_on;

  if(scope_dec_start_proto)
    scope_dec_proto = scope_dec_start_proto - 1;

  if(scope_dec_start_auto)
    scope_i2c_thr_auto = 1;

  return(1);
}

//At the start, after the scope settings: sector 711 read; not valid: the defaults, written at once
void scope_dec_settings_load(void)
{
  if((sd_card_read(DECODER_SETTINGS_SECTOR, 1, (uint8 *)dec_sector) != SD_OK) || !scope_dec_sector_take(dec_sector))
  {
    scope_dec_defaults();
    dec_sector_loaded = 1;
    scope_dec_settings_save();
    return;
  }

  dec_sector_loaded = 1;
}

//With the scope settings and when the settings page closes (not before the sector was read at the start)
void scope_dec_settings_save(void)
{
  if(!dec_sector_loaded)
    return;

  scope_dec_sector_fill(dec_sector);
  sd_card_write(DECODER_SETTINGS_SECTOR, 1, (uint8 *)dec_sector);
}
