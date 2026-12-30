//----------------------------------------------------------------------------------------------------------------------------------
//v1.01g1: USB Host for a USB serial generator (moved here from usb_interface.c, where v1.01g0 had it). See usb_host.h.
//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"
#include "usb_interface.h"
#include "timer.h"
#include "variables.h"
#include "usb_host.h"
#include "generator.h"   //v1.01g2: glog_* (generator log)
#include "logic_analyzer.h"   //v1.01i9: FX2 logic analyzers (la_is_fx2)

//==================================================================================================================================
//v1.01g0: USB HOST (see usb_host.h). MUSB host mode with the sunxi register layout (Linux musb/sunxi.c):
//POWER 0x40, DEVCTL 0x41, INDEX 0x42, INTUSB 0x4C; per endpoint (INDEX) 0x80.. as in device mode; host only:
//TXTYPE 0x8C, TXINTERVAL / NAKLIMIT0 0x8D, RXTYPE 0x8E, RXINTERVAL 0x8F, TXFUNCADDR 0x98, RXFUNCADDR 0x9C.
//The PHY's ID and VBUS are forced in ISCR (no pins on this board): ID low = host (A device), VBUS valid high.
//Everything is polled from the main loop / generator menu, the USB interrupt sources stay off.
//Endpoints of the scope: EP0 control, EP1 bulk OUT to the device, EP2 bulk IN from the device.
//==================================================================================================================================

#define UH_BASE              0x01C13000
#define UH_R8(o)             (*(volatile uint8  *)(UH_BASE + (o)))
#define UH_R16(o)            (*(volatile uint16 *)(UH_BASE + (o)))
#define UH_R32(o)            (*(volatile uint32 *)(UH_BASE + (o)))

#define UH_POWER             0x40
#define UH_DEVCTL            0x41
#define UH_INDEX             0x42
#define UH_VEND0             0x43
#define UH_INTUSB            0x4C
#define UH_TXMAXP            0x80
#define UH_CSR0              0x82
#define UH_TXCSR             0x82
#define UH_RXMAXP            0x84
#define UH_RXCSR             0x86
#define UH_COUNT0            0x88
#define UH_RXCOUNT           0x88
#define UH_TYPE0             0x8C
#define UH_TXTYPE            0x8C
#define UH_NAKLIMIT0         0x8D
#define UH_TXINTERVAL        0x8D
#define UH_RXTYPE            0x8E
#define UH_RXINTERVAL        0x8F
#define UH_TXFIFOSZ          0x90
#define UH_TXFIFOADD         0x92
#define UH_RXFIFOSZ          0x94
#define UH_RXFIFOADD         0x96
#define UH_TXFUNCADDR        0x98
#define UH_TXHUBADDR         0x9A
#define UH_TXHUBPORT         0x9B
#define UH_RXFUNCADDR        0x9C
#define UH_RXHUBADDR         0x9E
#define UH_RXHUBPORT         0x9F
#define UH_FIFO(n)           (0x00 + ((n) * 4))

#define UH_POWER_RESET       0x08
#define UH_POWER_HSMODE      0x10
#define UH_POWER_HSENAB      0x20

#define UH_DEVCTL_SESSION    0x01
#define UH_DEVCTL_LSDEV      0x20
#define UH_DEVCTL_FSDEV      0x40

#define UH_INT_CONNECT       0x10
#define UH_INT_DISCONNECT    0x20
#define UH_INT_VBUSERROR     0x80

#define UH_CSR0_RXPKTRDY     0x0001
#define UH_CSR0_TXPKTRDY     0x0002
#define UH_CSR0_RXSTALL      0x0004
#define UH_CSR0_SETUPPKT     0x0008
#define UH_CSR0_ERROR        0x0010
#define UH_CSR0_REQPKT       0x0020
#define UH_CSR0_STATUSPKT    0x0040
#define UH_CSR0_NAKTIMEOUT   0x0080
#define UH_CSR0_FLUSHFIFO    0x0100

#define UH_TXCSR_TXPKTRDY    0x0001
#define UH_TXCSR_ERROR       0x0004
#define UH_TXCSR_FLUSHFIFO   0x0008
#define UH_TXCSR_RXSTALL     0x0020
#define UH_TXCSR_CLRDATATOG  0x0040
#define UH_TXCSR_NAKTIMEOUT  0x0080
#define UH_TXCSR_MODE        0x2000

#define UH_RXCSR_RXPKTRDY    0x0001
#define UH_RXCSR_ERROR       0x0004
#define UH_RXCSR_DATAERR     0x0008
#define UH_RXCSR_FLUSHFIFO   0x0010
#define UH_RXCSR_REQPKT      0x0020
#define UH_RXCSR_RXSTALL     0x0040
#define UH_RXCSR_CLRDATATOG  0x0080

//ISCR: pull-ups, ID forced low (host), VBUS valid forced high
#define UH_ISCR_HOST         (USBC_BP_ISCR_DPDM_PULLUP_EN | USBC_BP_ISCR_ID_PULLUP_EN | (2 << 14) | (3 << 12))

#define UH_ADDR              1          //address given to the device
#define UH_CTRL_TIMEOUT_MS   500
#define UH_BULK_TIMEOUT_MS   200

static uint32 uh_state     = UH_STATE_OFF;
static uint32 uh_dev       = UH_DEV_NONE;
static uint32 uh_speed     = 2;        //TYPE register speed: 1 high, 2 full, 3 low
static uint32 uh_ep0_maxp  = 8;
static uint32 uh_out_ep    = 0;
static uint32 uh_out_maxp  = 64;
static uint32 uh_in_ep     = 0;
static uint32 uh_in_maxp   = 64;
static uint32 uh_ctrl_if   = 0;        //CDC: the communication interface
static uint32 uh_rx_pending = 0;
static uint32 uh_baud      = 115200;
static char   uh_format[4] = "8N1";
static uint32 uh_tried     = 0;        //1 = set up tried for the device now attached (no retry until it is unplugged)
static uint16 uh_vid       = 0;
static uint16 uh_pid       = 0;
static uint8  uh_buf[256];
static uint32 uh_step      = 0;        //diagnostics: enumeration step that failed, 0 = none
static uint32 uh_retries   = 0;        //v1.01j0: failed set ups of the device now attached (2 more tries)
static uint32 uh_enum_count = 0;       //v1.01i9: + 1 for every finished enumeration (the logic analyzer sees a new device)

static uint32 uh_tx_ok     = 0;        //diagnostics: commands sent, send errors, bytes received
static uint32 uh_tx_err    = 0;
static uint32 uh_rx_count  = 0;

uint32 usb_host_stats(void)
{
  return((uh_tx_ok % 100) | ((uh_tx_err % 100) << 8) | ((uh_rx_count % 100) << 16));
}

//Diagnostics for the generator menu: (failed step << 8) | DEVCTL
uint32 usb_host_debug(void)
{
  return((uh_step << 8) | ((uh_state != UH_STATE_OFF) ? UH_R8(UH_DEVCTL) : 0));
}

//----------------------------------------------------------------------------------------------------------------------------------

uint32 usb_host_active(void)
{
  return(uh_state != UH_STATE_OFF);
}

uint32 usb_host_state(void)
{
  return(uh_state);
}

uint32 usb_host_device(void)
{
  return(uh_dev);
}

void usb_host_forget(void)
{
  //A running session ends (USB disk or device mode started while the host was on)
  //The controller only changes from host back to device when VBUS drops: end the session, ID high, VBUS low
  //(usb_device_init then forces VBUS valid again and the device session starts)
  if(uh_state != UH_STATE_OFF)
  {
    UH_R8(UH_DEVCTL) = 0;
    *USBC_REG_ISCR = USBC_BP_ISCR_DPDM_PULLUP_EN | USBC_BP_ISCR_ID_PULLUP_EN | (3 << 14) | (2 << 12);
    timer0_delay(200);

    UH_R8(UH_POWER) = 0;
    UH_R8(UH_INDEX) = 0;
    UH_R8(UH_TXFUNCADDR) = 0;     //the same register as the device address (FADDR)
  }

  uh_state = UH_STATE_OFF;
  uh_dev   = UH_DEV_NONE;
  uh_tried = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------
//Wait until (CSR0 & mask) == want, or an error bit. 0 = ok, -1 error / timeout

static uint16 uh_last_csr0 = 0;   //v1.01g2: CSR0 of the last failed wait (log)

static int32 uh_wait_csr0(uint16 mask, uint16 want)
{
  uint32 start = timer0_get_ticks();
  uint16 csr;

  while(1)
  {
    csr = UH_R16(UH_CSR0);

    if(csr & (UH_CSR0_RXSTALL | UH_CSR0_ERROR | UH_CSR0_NAKTIMEOUT))
    {
      uh_last_csr0 = csr;
      return(-1);
    }

    if((csr & mask) == want)
      return(0);

    if((timer0_get_ticks() - start) > UH_CTRL_TIMEOUT_MS)
    {
      uh_last_csr0 = csr | 0x8000;   //bit 15: timeout
      return(-1);
    }
  }
}

//Abort a control transfer: clear the requests and errors, empty the FIFO
static void uh_ep0_abort(void)
{
  UH_R8(UH_INDEX) = 0;
  UH_R16(UH_CSR0) = 0;

  if(UH_R16(UH_CSR0) & (UH_CSR0_RXPKTRDY | UH_CSR0_TXPKTRDY))
    UH_R16(UH_CSR0) = UH_CSR0_FLUSHFIFO;

  UH_R16(UH_CSR0) = 0;
}

//Control transfer on EP0. Returns the number of data bytes (IN) / length (OUT), -1 on an error
static int32 uh_control2(uint8 reqtype, uint8 request, uint16 value, uint16 index, uint8 *data, uint16 length);

//v1.01g2: every control transfer goes into the generator log
static int32 uh_control(uint8 reqtype, uint8 request, uint16 value, uint16 index, uint8 *data, uint16 length)
{
  int32 r = uh_control2(reqtype, request, value, index, data, length);

  glog_begin();
  glog_s("CTRL ");
  glog_hex(reqtype, 2);
  glog_s(" ");
  glog_hex(request, 2);
  glog_s(" v=");
  glog_hex(value, 4);
  glog_s(" i=");
  glog_hex(index, 4);
  glog_s(" n=");
  glog_dec(length);

  if(r < 0)
  {
    glog_s(" ERROR CSR0=");
    glog_hex(uh_last_csr0, 4);
  }
  else if((reqtype & 0x80) && r)
  {
    glog_s(" ->");
    glog_hexbytes(data, (r > 8) ? 8 : r);
  }
  else
  {
    glog_s(" ok");
  }

  glog_end();

  return(r);
}

static int32 uh_control2(uint8 reqtype, uint8 request, uint16 value, uint16 index, uint8 *data, uint16 length)
{
  uint8  setup[8];
  uint32 done = 0;
  uint32 n;

  setup[0] = reqtype;
  setup[1] = request;
  setup[2] = value & 0xFF;
  setup[3] = value >> 8;
  setup[4] = index & 0xFF;
  setup[5] = index >> 8;
  setup[6] = length & 0xFF;
  setup[7] = length >> 8;

  UH_R8(UH_INDEX) = 0;

  //Setup stage
  usb_write_to_fifo((void *)(UH_BASE + UH_FIFO(0)), setup, 8);
  UH_R16(UH_CSR0) = UH_CSR0_SETUPPKT | UH_CSR0_TXPKTRDY;

  if(uh_wait_csr0(UH_CSR0_TXPKTRDY, 0) != 0)
  {
    uh_ep0_abort();
    return(-1);
  }

  if(length && (reqtype & 0x80))
  {
    //Data IN stage
    while(done < length)
    {
      UH_R16(UH_CSR0) = UH_CSR0_REQPKT;

      if(uh_wait_csr0(UH_CSR0_RXPKTRDY, UH_CSR0_RXPKTRDY) != 0)
      {
        uh_ep0_abort();
        return(-1);
      }

      n = UH_R16(UH_COUNT0) & 0x7F;

      if(n > (length - done))
        n = length - done;

      usb_read_from_fifo((void *)(UH_BASE + UH_FIFO(0)), &data[done], n);

      //Packet taken
      UH_R16(UH_CSR0) = 0;

      done += n;

      //Short packet: the end
      if(n < uh_ep0_maxp)
        break;
    }

    //Status stage: zero length OUT
    UH_R16(UH_CSR0) = UH_CSR0_STATUSPKT | UH_CSR0_TXPKTRDY;

    if(uh_wait_csr0(UH_CSR0_TXPKTRDY, 0) != 0)
    {
      uh_ep0_abort();
      return(-1);
    }

    UH_R16(UH_CSR0) = 0;
    return(done);
  }

  if(length)
  {
    //Data OUT stage
    while(done < length)
    {
      n = length - done;

      if(n > uh_ep0_maxp)
        n = uh_ep0_maxp;

      usb_write_to_fifo((void *)(UH_BASE + UH_FIFO(0)), &data[done], n);
      UH_R16(UH_CSR0) = UH_CSR0_TXPKTRDY;

      if(uh_wait_csr0(UH_CSR0_TXPKTRDY, 0) != 0)
      {
        uh_ep0_abort();
        return(-1);
      }

      done += n;
    }
  }

  //Status stage: zero length IN
  UH_R16(UH_CSR0) = UH_CSR0_STATUSPKT | UH_CSR0_REQPKT;

  if(uh_wait_csr0(UH_CSR0_RXPKTRDY, UH_CSR0_RXPKTRDY) != 0)
  {
    uh_ep0_abort();
    return(-1);
  }

  UH_R16(UH_CSR0) = 0;

  return(length);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Serial set up

#if 0 //v1.01g2: replaced by the set up of the new Linux ch341 driver (version of the chip decides bit 7 and the LCR write)
//CH340 line control register from "8N1" style text: 0x80 RX on, 0x40 TX on, 0x03 8 bits, 0x08 parity, 0x10 even, 0x04 2 stop
static uint16 uh_ch340_lcr(void)
{
  uint16 lcr = 0xC0 | 0x03;

  if((uh_format[1] == 'E') || (uh_format[1] == 'e'))
    lcr |= 0x08 | 0x10;
  else if((uh_format[1] == 'O') || (uh_format[1] == 'o'))
    lcr |= 0x08;

  if(uh_format[2] == '2')
    lcr |= 0x04;

  return(lcr);
}

static int32 uh_ch340_setup(void)
{
  uint32 factor, divisor;
  uint16 a;

  //Version, serial init
  if(uh_control(0xC0, 0x5F, 0, 0, uh_buf, 2) < 0)
    return(-1);

  if(uh_control(0x40, 0xA1, 0, 0, 0, 0) < 0)
    return(-1);

  //Baud rate (CH341 clock 12 MHz: factor and divisor, as the older Linux ch341 driver)
  factor  = 1532620800 / (uh_baud ? uh_baud : 9600);
  divisor = 3;

  while((factor > 0xFFF0) && divisor)
  {
    factor >>= 3;
    divisor--;
  }

  if(factor > 0xFFF0)
    factor = 0xFFF0;

  factor = 0x10000 - factor;
  //Bit 7: the CH340 sends received bytes at once, not only after a full 32 byte packet
  a = (factor & 0xFF00) | divisor | 0x80;

  if(uh_control(0x40, 0x9A, 0x1312, a, 0, 0) < 0)
    return(-1);

  if(uh_control(0x40, 0x9A, 0x0F2C, factor & 0xFF, 0, 0) < 0)
    return(-1);

  //Data bits, parity, stop bits, receiver and transmitter on
  if(uh_control(0x40, 0x9A, 0x2518, uh_ch340_lcr(), 0, 0) < 0)
    return(-1);

  //DTR and RTS on (the bits are active low)
  if(uh_control(0x40, 0xA4, (uint16)~(0x20 | 0x40), 0, 0, 0) < 0)
    return(-1);

  return(0);
}

#endif

static uint32 uh_ch340_version = 0;

//v1.01g2: line control from the format text "DPS": data bits 5..8, parity N E O M S, stop 1 / 2
//CH341 LCR: 0x80 RX on, 0x40 TX on, 0x03..0x00 8..5 bits, 0x04 2 stop, 0x08 parity, 0x10 even, 0x20 mark / space
static uint16 uh_ch340_lcr(void)
{
  uint16 lcr = 0xC0;
  char   p = uh_format[1];

  if((uh_format[0] >= '5') && (uh_format[0] <= '8'))
    lcr |= uh_format[0] - '5';
  else
    lcr |= 0x03;

  if((p == 'E') || (p == 'e'))      lcr |= 0x08 | 0x10;
  else if((p == 'O') || (p == 'o')) lcr |= 0x08;
  else if((p == 'M') || (p == 'm')) lcr |= 0x08 | 0x20;
  else if((p == 'S') || (p == 's')) lcr |= 0x08 | 0x20 | 0x10;

  if(uh_format[2] == '2')
    lcr |= 0x04;

  return(lcr);
}

//v1.01g2: prescaler / divisor as ch341_get_divisor of the new Linux driver (48 MHz clock):
//returns (0x100 - div) << 8 | fact << 2 | ps
#define CH341_CLKRATE        48000000
#define CH341_CLK_DIV(ps, f) (1 << (12 - (3 * (ps)) - (f)))

static uint16 uh_ch340_divisor(uint32 speed)
{
  int32  ps;
  uint32 fact = 1, div, clk_div, minrate;

  //Limits: 46 .. 2 000 000
  if(speed < 46)
    speed = 46;

  if(speed > 2000000)
    speed = 2000000;

  for(ps = 3; ps >= 0; ps--)
  {
    minrate = CH341_CLKRATE / (CH341_CLK_DIV(ps, 1) * 512);

    if(speed >= minrate)
      break;
  }

  if(ps < 0)
    ps = 0;

  clk_div = CH341_CLK_DIV(ps, fact);
  div = CH341_CLKRATE / (clk_div * speed);

  //Halve the base clock when the divisor does not fit
  if((div < 9) || (div > 255))
  {
    div /= 2;
    clk_div *= 2;
    fact = 0;
  }

  if(div < 2)
    div = 2;

  //Next divisor when the rate is closer to the one asked for
  if(((16 * CH341_CLKRATE) / (clk_div * div)) - (16 * speed) >= (16 * speed) - ((16 * CH341_CLKRATE) / (clk_div * (div + 1))))
    div++;

  //Lower base clock with an even divisor
  if((fact == 1) && ((div % 2) == 0))
  {
    div /= 2;
    fact = 0;
  }

  return((uint16)(((0x100 - div) << 8) | (fact << 2) | ps));
}

static int32 uh_ch340_setup(void)
{
  uint16 val, lcr;

  //Version (2 bytes, the first one counts)
  if(uh_control(0xC0, 0x5F, 0, 0, uh_buf, 2) < 0)
    return(-1);

  uh_ch340_version = uh_buf[0];

  glog_begin();
  glog_s("CH340 version 0x");
  glog_hex(uh_ch340_version, 2);
  glog_end();

  //Serial init
  if(uh_control(0x40, 0xA1, 0, 0, 0, 0) < 0)
    return(-1);

  //Baud rate; bit 7 (send received bytes at once) for versions above 0x27 (inverted on 0x27 as Linux says)
  val = uh_ch340_divisor(uh_baud ? uh_baud : 9600);

  if(uh_ch340_version > 0x27)
    val |= 0x80;

  glog_begin();
  glog_s("CH340 baud ");
  glog_dec(uh_baud);
  glog_s(" -> 0x1312 = 0x");
  glog_hex(val, 4);
  glog_end();

  if(uh_control(0x40, 0x9A, 0x1312, val, 0, 0) < 0)
    return(-1);

  //Line control only on version 0x30 and up (older chips: 8N1, register not written, as Linux)
  lcr = uh_ch340_lcr();

  glog_begin();
  glog_s("CH340 format ");
  glog_s(uh_format);

  if(uh_ch340_version >= 0x30)
  {
    glog_s(" -> LCR 0x2518 = 0x");
    glog_hex(lcr, 2);
    glog_end();

    if(uh_control(0x40, 0x9A, 0x2518, lcr, 0, 0) < 0)
      return(-1);
  }
  else
  {
    glog_s(" -> LCR not written (version < 0x30: 8N1 only)");
    glog_end();
  }

  //DTR and RTS on (the bits are active low)
  if(uh_control(0x40, 0xA4, (uint16)~(0x20 | 0x40), 0, 0, 0) < 0)
    return(-1);

  glog_line("CH340 ready (DTR, RTS on)");

  return(0);
}

static int32 uh_cdc_setup(void)
{
  uint8 lc[7];

  lc[0] = uh_baud & 0xFF;
  lc[1] = (uh_baud >> 8) & 0xFF;
  lc[2] = (uh_baud >> 16) & 0xFF;
  lc[3] = (uh_baud >> 24) & 0xFF;
  lc[4] = (uh_format[2] == '2') ? 2 : 0;
  lc[5] = ((uh_format[1] == 'E') || (uh_format[1] == 'e')) ? 2 : ((uh_format[1] == 'O') || (uh_format[1] == 'o')) ? 1 :
          ((uh_format[1] == 'M') || (uh_format[1] == 'm')) ? 3 : ((uh_format[1] == 'S') || (uh_format[1] == 's')) ? 4 : 0;   //v1.01g2: mark, space
  lc[6] = ((uh_format[0] >= '5') && (uh_format[0] <= '8')) ? (uh_format[0] - '0') : 8;   //v1.01g2

  //SET_LINE_CODING, SET_CONTROL_LINE_STATE (DTR, RTS); a device that refuses them may still work
  uh_control(0x21, 0x20, 0, uh_ctrl_if, lc, 7);
  uh_control(0x21, 0x22, 3, uh_ctrl_if, 0, 0);

  return(0);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Bulk endpoints of the scope: EP1 OUT (TX FIFO at 64), EP2 IN (RX FIFO at 576), 512 byte FIFOs, single buffered

static void uh_setup_bulk(void)
{
  uint8 type = (uh_speed << 6) | (2 << 4);

  UH_R8(UH_INDEX) = 1;
  UH_R8(UH_TXFUNCADDR) = UH_ADDR;
  UH_R8(UH_TXHUBADDR)  = 0;
  UH_R8(UH_TXHUBPORT)  = 0;
  UH_R16(UH_TXMAXP)    = uh_out_maxp;
  UH_R8(UH_TXTYPE)     = type | (uh_out_ep & 0x0F);
  UH_R8(UH_TXINTERVAL) = 0;                 //NAK limit off
  UH_R8(UH_TXFIFOSZ)   = 6;                 //512 bytes
  UH_R16(UH_TXFIFOADD) = 64 / 8;
  UH_R16(UH_TXCSR)     = UH_TXCSR_MODE | UH_TXCSR_CLRDATATOG | UH_TXCSR_FLUSHFIFO;
  UH_R16(UH_TXCSR)     = UH_TXCSR_MODE;

  UH_R8(UH_INDEX) = 2;
  UH_R8(UH_RXFUNCADDR) = UH_ADDR;
  UH_R8(UH_RXHUBADDR)  = 0;
  UH_R8(UH_RXHUBPORT)  = 0;
  UH_R16(UH_RXMAXP)    = uh_in_maxp;
  UH_R8(UH_RXTYPE)     = type | (uh_in_ep & 0x0F);
  UH_R8(UH_RXINTERVAL) = 0;
  UH_R8(UH_RXFIFOSZ)   = 6;
  UH_R16(UH_RXFIFOADD) = (64 + 512) / 8;
  UH_R16(UH_RXCSR)     = UH_RXCSR_CLRDATATOG | UH_RXCSR_FLUSHFIFO;
  UH_R16(UH_RXCSR)     = 0;

  UH_R8(UH_INDEX) = 0;

  uh_rx_pending = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01g2: more USB serial chips: CP210x, FTDI, PL2303; detection by VID, forcing by the profile (usb=)

static uint32 uh_force     = 0;     //0 = detect, else UH_DEV_* from the profile
static uint32 uh_cdc_found = 0;

static const char *uh_dev_name(uint32 dev)
{
  switch(dev)
  {
    case UH_DEV_CH340:  return("CH340/CH341");
    case UH_DEV_CDC:    return("CDC-ACM");
    case UH_DEV_CP210X: return("CP210x");
    case UH_DEV_FTDI:   return("FTDI");
    case UH_DEV_PL2303: return("PL2303");
    case UH_DEV_FX2:    return("FX2 logic analyzer");   //v1.01i9
    case UH_DEV_NONE:   return("none");
  }

  return("unknown");
}

static uint32 uh_detect(uint32 cdc)
{
  if(uh_vid == 0x1A86) return(UH_DEV_CH340);
  if(uh_vid == 0x10C4) return(UH_DEV_CP210X);
  if(uh_vid == 0x0403) return(UH_DEV_FTDI);
  if(uh_vid == 0x067B) return(UH_DEV_PL2303);
  if(cdc)              return(UH_DEV_CDC);

  return(UH_DEV_GENERIC);
}

//"auto", "ch340", "cdc", "cp210x", "ftdi", "pl2303" (any case)
void usb_host_set_chip(const char *usb)
{
  char   t[8];
  uint32 i;

  for(i = 0; (i < 7) && usb && usb[i]; i++)
    t[i] = ((usb[i] >= 'A') && (usb[i] <= 'Z')) ? (usb[i] + 32) : usb[i];

  t[i] = 0;

  uh_force = 0;

  if((t[0] == 'c') && (t[1] == 'h'))      uh_force = UH_DEV_CH340;
  else if((t[0] == 'c') && (t[1] == 'd')) uh_force = UH_DEV_CDC;
  else if((t[0] == 'c') && (t[1] == 'p')) uh_force = UH_DEV_CP210X;
  else if(t[0] == 'f')                    uh_force = UH_DEV_FTDI;
  else if(t[0] == 'p' && t[1] == 'l')     uh_force = UH_DEV_PL2303;
}

//Parts of the format text
static uint32 uh_fmt_bits(void)
{
  return(((uh_format[0] >= '5') && (uh_format[0] <= '8')) ? (uh_format[0] - '0') : 8);
}

//0 none, 1 odd, 2 even, 3 mark, 4 space (CDC / CP210x / FTDI numbering)
static uint32 uh_fmt_parity(void)
{
  char p = uh_format[1];

  if((p == 'O') || (p == 'o')) return(1);
  if((p == 'E') || (p == 'e')) return(2);
  if((p == 'M') || (p == 'm')) return(3);
  if((p == 'S') || (p == 's')) return(4);

  return(0);
}

static uint32 uh_fmt_stop2(void)
{
  return(uh_format[2] == '2');
}

//CP210x: interface enable, baud rate (4 bytes), line control, DTR / RTS
static int32 uh_cp210x_setup(void)
{
  uint8 b[4];

  b[0] = uh_baud & 0xFF;
  b[1] = (uh_baud >> 8) & 0xFF;
  b[2] = (uh_baud >> 16) & 0xFF;
  b[3] = (uh_baud >> 24) & 0xFF;

  if(uh_control(0x41, 0x00, 0x0001, 0, 0, 0) < 0)
    return(-1);

  if(uh_control(0x41, 0x1E, 0, 0, b, 4) < 0)
    return(-1);

  if(uh_control(0x41, 0x03, (uint16)((uh_fmt_bits() << 8) | (uh_fmt_parity() << 4) | (uh_fmt_stop2() ? 2 : 0)), 0, 0, 0) < 0)
    return(-1);

  if(uh_control(0x41, 0x07, 0x0303, 0, 0, 0) < 0)
    return(-1);

  return(0);
}

//FTDI (FT232R / BM class, 3 MHz base): divisor with 1/8 steps, value and index of SET_BAUDRATE
static uint32 uh_ftdi_divisor(uint32 baud)
{
  static const uint8 frac[8] = { 0, 3, 2, 4, 1, 5, 6, 7 };
  uint32 d8 = (3000000 * 8) / (baud ? baud : 9600);
  uint32 enc = (d8 >> 3) | ((uint32)frac[d8 & 7] << 14);

  if(enc == 1)
    enc = 0;
  else if(enc == 0x4001)
    enc = 1;

  return(enc);
}

static int32 uh_ftdi_setup(void)
{
  uint32 enc = uh_ftdi_divisor(uh_baud);

  glog_begin();
  glog_s("FTDI baud ");
  glog_dec(uh_baud);
  glog_s(" -> divisor 0x");
  glog_hex(enc, 5);
  glog_end();

  //Reset, baud rate, data format, flow control off, DTR / RTS on
  if(uh_control(0x40, 0x00, 0, 0, 0, 0) < 0)
    return(-1);

  if(uh_control(0x40, 0x03, enc & 0xFFFF, enc >> 16, 0, 0) < 0)
    return(-1);

  if(uh_control(0x40, 0x04, (uint16)(uh_fmt_bits() | (uh_fmt_parity() << 8) | (uh_fmt_stop2() ? (2 << 11) : 0)), 0, 0, 0) < 0)
    return(-1);

  uh_control(0x40, 0x02, 0, 0, 0, 0);

  if(uh_control(0x40, 0x01, 0x0303, 0, 0, 0) < 0)
    return(-1);

  return(0);
}

//PL2303: the vendor start sequence of Linux (HX), then CDC style line coding
static int32 uh_pl2303_setup(void)
{
  uint8 b[2];

  uh_control(0xC0, 0x01, 0x8484, 0, b, 1);
  uh_control(0x40, 0x01, 0x0404, 0, 0, 0);
  uh_control(0xC0, 0x01, 0x8484, 0, b, 1);
  uh_control(0xC0, 0x01, 0x8383, 0, b, 1);
  uh_control(0xC0, 0x01, 0x8484, 0, b, 1);
  uh_control(0x40, 0x01, 0x0404, 1, 0, 0);
  uh_control(0xC0, 0x01, 0x8484, 0, b, 1);
  uh_control(0xC0, 0x01, 0x8383, 0, b, 1);
  uh_control(0x40, 0x01, 0x0000, 1, 0, 0);
  uh_control(0x40, 0x01, 0x0001, 0, 0, 0);
  uh_control(0x40, 0x01, 0x0002, 0x44, 0, 0);

  uh_ctrl_if = 0;

  return(uh_cdc_setup());
}

static int32 uh_cdc_setup(void);
static int32 uh_ch340_setup(void);

//Line settings for the chip found
static int32 uh_line_setup(void)
{
  glog_begin();
  glog_s("Line ");
  glog_dec(uh_baud);
  glog_s(" ");
  glog_s(uh_format);
  glog_s(" on ");
  glog_s(uh_dev_name(uh_dev));
  glog_end();

  switch(uh_dev)
  {
    case UH_DEV_CH340:  return(uh_ch340_setup());
    case UH_DEV_CP210X: return(uh_cp210x_setup());
    case UH_DEV_FTDI:   return(uh_ftdi_setup());
    case UH_DEV_PL2303: return(uh_pl2303_setup());
    case UH_DEV_CDC:    return(uh_cdc_setup());
  }

  return(-1);
}

//New line settings while connected (Comm window): the chip is set up again
void usb_host_set_line(uint32 baud, const char *format)
{
  uint32 i;

  uh_baud = baud ? baud : 9600;

  for(i = 0; (i < 3) && format && format[i]; i++)
    uh_format[i] = format[i];

  if(i == 3)
    uh_format[3] = 0;

  if(uh_state == UH_STATE_READY)
  {
    if(uh_line_setup() != 0)
      glog_line("Serial set up FAILED");
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//Reset, address, descriptors, configuration, serial set up. 0 when ready

static int32 uh_enumerate(void)
{
  int32  n;
  uint32 total, i, cfgvalue;
  uint32 ifclass = 0, ifnum = 0;
  uint32 in_ep = 0, in_maxp = 0, out_ep = 0, out_maxp = 0;
  uint32 data_in = 0, data_in_maxp = 0, data_out = 0, data_out_maxp = 0;
  uint32 cdc_found = 0;
  uint32 fx2 = 0;          //v1.01i9: an FX2 logic analyzer (no serial set up, its own bulk IN)

  uh_dev = UH_DEV_NONE;

  //Let the device settle, then bus reset
  timer0_delay(100);
  UH_R8(UH_POWER) |= UH_POWER_RESET;
  timer0_delay(60);
  UH_R8(UH_POWER) &= ~UH_POWER_RESET;
  timer0_delay(20);

  //Speed
  if(UH_R8(UH_POWER) & UH_POWER_HSMODE)
    uh_speed = 1;
  else if(UH_R8(UH_DEVCTL) & UH_DEVCTL_LSDEV)
    uh_speed = 3;
  else
    uh_speed = 2;

  uh_step = 1;

  //EP0 to address 0, 8 bytes until the descriptor tells more
  uh_ep0_maxp = 8;
  UH_R8(UH_INDEX)      = 0;
  UH_R8(UH_TXFUNCADDR) = 0;
  UH_R8(UH_TXHUBADDR)  = 0;
  UH_R8(UH_TXHUBPORT)  = 0;
  UH_R8(UH_TYPE0)      = uh_speed << 6;
  UH_R8(UH_NAKLIMIT0)  = 0;

  if(uh_control(0x80, 0x06, 0x0100, 0, uh_buf, 8) < 8)
    return(-1);

  uh_ep0_maxp = uh_buf[7] ? uh_buf[7] : 8;

  uh_step = 2;

  //Address
  if(uh_control(0x00, 0x05, UH_ADDR, 0, 0, 0) < 0)
    return(-1);

  timer0_delay(10);
  UH_R8(UH_INDEX)      = 0;
  UH_R8(UH_TXFUNCADDR) = UH_ADDR;

  uh_step = 3;

  //Device descriptor
  if(uh_control(0x80, 0x06, 0x0100, 0, uh_buf, 18) < 18)
    return(-1);

  uh_vid = uh_buf[8]  | (uh_buf[9] << 8);
  uh_pid = uh_buf[10] | (uh_buf[11] << 8);

  //v1.01i9: FX2 logic analyzer by VID:PID (with or without its firmware loaded, the IDs stay the same)
  fx2 = la_is_fx2(uh_vid, uh_pid);

  uh_step = 4;

  //Configuration descriptor: first the header, then all
  if(uh_control(0x80, 0x06, 0x0200, 0, uh_buf, 9) < 9)
    return(-1);

  total = uh_buf[2] | (uh_buf[3] << 8);

  if(total > sizeof(uh_buf))
    total = sizeof(uh_buf);

  n = uh_control(0x80, 0x06, 0x0200, 0, uh_buf, total);

  if(n < 9)
    return(-1);

  cfgvalue = uh_buf[5];

  //Interfaces and bulk endpoints (the ones of a CDC data interface preferred)
  for(i = 0; (i + 2) <= (uint32)n; )
  {
    uint32 len  = uh_buf[i];
    uint32 type = uh_buf[i + 1];

    if((len < 2) || ((i + len) > (uint32)n))
      break;

    if((type == 4) && (len >= 9))
    {
      ifnum   = uh_buf[i + 2];
      ifclass = uh_buf[i + 5];

      if(ifclass == 0x02)
      {
        uh_ctrl_if = ifnum;
        cdc_found  = 1;
      }
    }
    else if((type == 5) && (len >= 7) && ((uh_buf[i + 3] & 3) == 2))
    {
      uint32 ep   = uh_buf[i + 2];
      uint32 maxp = uh_buf[i + 4] | (uh_buf[i + 5] << 8);

      if(ep & 0x80)
      {
        if(!in_ep)  { in_ep = ep;  in_maxp = maxp; }
        if(ifclass == 0x0A) { data_in = ep; data_in_maxp = maxp; }
      }
      else
      {
        if(!out_ep) { out_ep = ep; out_maxp = maxp; }
        if(ifclass == 0x0A) { data_out = ep; data_out_maxp = maxp; }
      }
    }

    i += len;
  }

  if(data_in && data_out)
  {
    in_ep = data_in;   in_maxp = data_in_maxp;
    out_ep = data_out; out_maxp = data_out_maxp;
  }

  uh_step = 5;

#if 0 //v1.01i9: an FX2 without its firmware has no bulk endpoints in use, fx2lafw only an IN one
  if(!in_ep || !out_ep)
    return(-1);
#endif
  if(!fx2 && (!in_ep || !out_ep))
    return(-1);

  uh_in_ep    = in_ep & 0x0F;
  uh_in_maxp  = in_maxp ? in_maxp : 64;
  uh_out_ep   = out_ep & 0x0F;
  uh_out_maxp = out_maxp ? out_maxp : 64;

  uh_step = 6;

  //Configuration
  if(uh_control(0x00, 0x09, cfgvalue, 0, 0, 0) < 0)
    return(-1);

  //v1.01i9: FX2 logic analyzer: configured, the rest is done by logic_analyzer.c (firmware, bulk IN)
  if(fx2)
  {
    uh_dev  = UH_DEV_FX2;
    uh_step = 0;
    uh_enum_count++;

    glog_begin();
    glog_s("Device VID:PID ");
    glog_hex(uh_vid, 4);
    glog_s(":");
    glog_hex(uh_pid, 4);
    glog_s(" -> FX2 logic analyzer, speed ");
    glog_s((uh_speed == 1) ? "high" : (uh_speed == 3) ? "low" : "full");
    glog_s(", EP0 ");
    glog_dec(uh_ep0_maxp);
    glog_s(", config ");
    glog_dec(cfgvalue);
    glog_end();

    return(0);
  }

  uh_setup_bulk();
  uh_step = 7;

#if 0 //v1.01g2: only CH340 and CDC were set up, any other chip was used without baud rate (and shown green)
  //Serial set up by the kind of device
  if((uh_vid == 0x1A86) && ((uh_pid == 0x7523) || (uh_pid == 0x5523) || (uh_pid == 0x7522)))
  {
    uh_dev = UH_DEV_CH340;

    if(uh_ch340_setup() != 0)
      return(-1);
  }
  else if(cdc_found)
  {
    uh_dev = UH_DEV_CDC;
    uh_cdc_setup();
  }
  else
  {
    uh_dev = UH_DEV_GENERIC;
  }
#endif
  //v1.01g2: the chip by VID (or forced by the profile's usb=), each with its own set up; unknown = error (orange)
  uh_cdc_found = cdc_found;
  uh_dev = uh_force ? uh_force : uh_detect(cdc_found);

  glog_begin();
  glog_s("Device VID:PID ");
  glog_hex(uh_vid, 4);
  glog_s(":");
  glog_hex(uh_pid, 4);
  glog_s(" -> ");
  glog_s(uh_dev_name(uh_dev));
  glog_s(uh_force ? " (forced by usb=)" : " (detected)");
  glog_end();

  glog_begin();
  glog_s("Speed ");
  glog_s((uh_speed == 1) ? "high" : (uh_speed == 3) ? "low" : "full");
  glog_s(", EP0 ");
  glog_dec(uh_ep0_maxp);
  glog_s(", OUT ep ");
  glog_dec(uh_out_ep);
  glog_s(" max ");
  glog_dec(uh_out_maxp);
  glog_s(", IN ep ");
  glog_dec(uh_in_ep);
  glog_s(" max ");
  glog_dec(uh_in_maxp);
  glog_end();

  if(uh_dev == UH_DEV_GENERIC)
  {
    glog_line("Unknown USB serial chip: not used (send me the VID:PID)");
    return(-1);
  }

  if(uh_line_setup() != 0)
  {
    glog_line("Serial set up FAILED");
    return(-1);
  }

  uh_step = 0;
  uh_enum_count++;   //v1.01i9

  return(0);
}

//----------------------------------------------------------------------------------------------------------------------------------

void usb_host_start(uint32 baud, const char *format)
{
  uint32 i;

  uh_baud = baud ? baud : 115200;

  for(i = 0; (i < 3) && format && format[i]; i++)
    uh_format[i] = format[i];

  uh_format[i ? i : 0] = 0;

  if(!i)
  {
    uh_format[0] = '8';
    uh_format[1] = 'N';
    uh_format[2] = '1';
    uh_format[3] = 0;
  }

  if(uh_state != UH_STATE_OFF)
    return;

  //Device mode off: interrupts off, no pull-up on D+
  usb_device_disable();

  //No USB interrupt sources in host mode (polled)
  *USBC_REG_INTUSBE = 0;
  *USBC_REG_INTTXE  = 0;
  *USBC_REG_INTRXE  = 0;

  //The device mode session (B device) is still running, the ID pin is only looked at when a new session starts.
  //End it first: VBUS forced low, ID low (as Linux phy-sun4i-usb does on a change to host)
  UH_R8(UH_DEVCTL) = 0;
  *USBC_REG_ISCR = UH_ISCR_HOST & ~(1 << 12);   //VBUS force: 2 = low
  timer0_delay(200);

  //Now VBUS valid again
  *USBC_REG_ISCR = UH_ISCR_HOST;
  timer0_delay(10);

  //PIO mode, high speed allowed, session on
  UH_R8(UH_VEND0)  = 0;
  UH_R8(UH_POWER)  = UH_POWER_HSENAB;
  UH_R8(UH_DEVCTL) = UH_DEVCTL_SESSION;

  //Old interrupt flags away
  (void)UH_R8(UH_INTUSB);
  *USBC_REG_INTTX = 0xFFFF;
  *USBC_REG_INTRX = 0xFFFF;

  uh_state = UH_STATE_WAIT;
  uh_dev   = UH_DEV_NONE;
  uh_tried = 0;

  uh_tx_ok = uh_tx_err = uh_rx_count = 0;

  //v1.01g2: a new log file for this session
  glog_session_start();
  glog_begin();
  glog_s("USB Host start, line ");
  glog_dec(uh_baud);
  glog_s(" ");
  glog_s(uh_format);
  glog_s(", chip ");
  glog_s(uh_force ? uh_dev_name(uh_force) : "auto");
  glog_s(", ISCR=");
  glog_hex(*USBC_REG_ISCR, 8);
  glog_s(" DEVCTL=");
  glog_hex(UH_R8(UH_DEVCTL), 2);
  glog_end();
}

void usb_host_stop(void)
{
  if(uh_state == UH_STATE_OFF)
    return;

  glog_line("USB Host stop, USB back to device mode");
  glog_flush();

  //End the session
  UH_R8(UH_DEVCTL) = 0;
  timer0_delay(20);

  usb_host_forget();

  //Back to the device mode as set (serial link to the PC or nothing, as after the start)
#if 0 //v1.01l1: without the 0.7 s of fixed waits (EXIT of the logic analyzer)
  usb_device_init();
#endif
  usb_device_init_fast = 1;
  usb_device_init();
  usb_device_init_fast = 0;

  if(USB_CH340 == 1)
  {
    usb_device_enable();
  }
}

void usb_host_poll(void)
{
  uint8 irq, devctl;

  if(uh_state == UH_STATE_OFF)
    return;

  irq    = UH_R8(UH_INTUSB);

  //The flags stay set until written back (a stuck DISCONNECT restarted the set up on every poll)
  if(irq)
    UH_R8(UH_INTUSB) = irq;

  devctl = UH_R8(UH_DEVCTL);

  //v1.01g2: events into the log (SOF left out, it comes every frame)
  if(irq & ~0x08)
  {
    glog_begin();
    glog_s("INTUSB=");
    glog_hex(irq, 2);
    glog_s(" DEVCTL=");
    glog_hex(devctl, 2);
    glog_s((irq & UH_INT_CONNECT) ? " connect" : "");
    glog_s((irq & UH_INT_DISCONNECT) ? " disconnect" : "");
    glog_s((irq & UH_INT_VBUSERROR) ? " VBUS error" : "");
    glog_end();
  }

  //Session dropped (VBUS error): on again
  if((irq & UH_INT_VBUSERROR) || !(devctl & UH_DEVCTL_SESSION))
  {
    UH_R8(UH_DEVCTL) = UH_DEVCTL_SESSION;
  }

  //Device gone
  if(irq & UH_INT_DISCONNECT)
  {
    uh_state = UH_STATE_WAIT;
    uh_dev   = UH_DEV_NONE;
    uh_tried = 0;
    uh_retries = 0;     //v1.01j0
  }

  //Device there (connect flag or the line state) and not set up yet
  if((uh_state == UH_STATE_WAIT) && !uh_tried && ((irq & UH_INT_CONNECT) || (devctl & (UH_DEVCTL_LSDEV | UH_DEVCTL_FSDEV))))
  {
    uh_tried = 1;

    glog_line("Device found: reset and set up");

    if(uh_enumerate() == 0)
    {
      uh_state = UH_STATE_READY;
      uh_retries = 0;     //v1.01j0
      glog_line("READY");
    }
    //v1.01j0: two more tries after a pause (a bad contact while plugging in)
    else if(uh_retries < 2)
    {
      uh_retries++;
      uh_tried = 0;
      glog_begin();
      glog_s("ERROR at step ");
      glog_dec(uh_step);
      glog_s(", try again (");
      glog_dec(uh_retries);
      glog_s(" of 2)");
      glog_end();
      timer0_delay(300);
    }
    else
    {
      uh_state = UH_STATE_ERROR;
      glog_begin();
      glog_s("ERROR at step ");
      glog_dec(uh_step);
      glog_s(" (unplug and plug in again for a new try)");
      glog_end();
    }
  }

  //After an error: unplugged (line state gone) means a new try on the next connect
  if((uh_state == UH_STATE_ERROR) && !(devctl & (UH_DEVCTL_LSDEV | UH_DEVCTL_FSDEV)))
  {
    uh_state = UH_STATE_WAIT;
    uh_tried = 0;
  }
}

uint32 usb_host_write(const uint8 *data, uint32 length)
{
  uint32 n, start;
  uint16 csr;

  if(uh_state != UH_STATE_READY)
  {
    glog_line("TX not sent: no device ready");
    return(0);
  }

  //v1.01i9: not to a logic analyzer (no bulk OUT set up)
  if(uh_dev == UH_DEV_FX2)
    return(0);

  //v1.01g2: what goes out, as text and hex
  glog_begin();
  glog_s("TX ");
  glog_dec(length);
  glog_s(": ");
  glog_text(data, length);
  glog_s(" |");
  glog_hexbytes(data, length);
  glog_end();

  UH_R8(UH_INDEX) = 1;

  while(length)
  {
    n = (length > uh_out_maxp) ? uh_out_maxp : length;

    //Previous packet gone?
    start = timer0_get_ticks();

    while((csr = UH_R16(UH_TXCSR)) & UH_TXCSR_TXPKTRDY)
    {
      if((timer0_get_ticks() - start) > UH_BULK_TIMEOUT_MS)
        break;
    }

    if(csr & (UH_TXCSR_TXPKTRDY | UH_TXCSR_ERROR | UH_TXCSR_RXSTALL | UH_TXCSR_NAKTIMEOUT))
    {
      //Not taken: empty the FIFO, errors off
      UH_R16(UH_TXCSR) = UH_TXCSR_MODE | UH_TXCSR_FLUSHFIFO;
      UH_R16(UH_TXCSR) = UH_TXCSR_MODE;
      UH_R8(UH_INDEX) = 0;
      uh_tx_err++;
      glog_begin();
      glog_s("TX ERROR TXCSR=");
      glog_hex(csr, 4);
      glog_end();
      return(0);
    }

    usb_write_to_fifo((void *)(UH_BASE + UH_FIFO(1)), (void *)data, n);
    UH_R16(UH_TXCSR) = UH_TXCSR_MODE | UH_TXCSR_TXPKTRDY;

    data   += n;
    length -= n;
  }

  //Wait for the last packet
  start = timer0_get_ticks();

  while((csr = UH_R16(UH_TXCSR)) & UH_TXCSR_TXPKTRDY)
  {
    if((timer0_get_ticks() - start) > UH_BULK_TIMEOUT_MS)
      break;
  }

  UH_R8(UH_INDEX) = 0;

  if(csr & (UH_TXCSR_TXPKTRDY | UH_TXCSR_ERROR | UH_TXCSR_RXSTALL | UH_TXCSR_NAKTIMEOUT))
  {
    UH_R8(UH_INDEX) = 1;
    UH_R16(UH_TXCSR) = UH_TXCSR_MODE | UH_TXCSR_FLUSHFIFO;
    UH_R16(UH_TXCSR) = UH_TXCSR_MODE;
    UH_R8(UH_INDEX) = 0;
    uh_tx_err++;
    glog_begin();
    glog_s("TX ERROR (last packet) TXCSR=");
    glog_hex(csr, 4);
    glog_end();
    return(0);
  }

  uh_tx_ok++;

  return(1);
}

//v1.01g3: received bytes for one log line
static uint8  uh_rxl[32];
static uint32 uh_rxl_n = 0;
static uint32 uh_rxl_t = 0;

static void uh_rx_log(void)
{
  glog_begin();
  glog_s("RX ");
  glog_dec(uh_rxl_n);
  glog_s(": ");
  glog_text(uh_rxl, uh_rxl_n);
  glog_s(" |");
  glog_hexbytes(uh_rxl, uh_rxl_n);
  glog_end();

  uh_rxl_n = 0;
}

int32 usb_host_read(uint8 *buffer, uint32 size)
{
  uint16 csr;
  uint32 n = 0;

  if(uh_state != UH_STATE_READY)
    return(0);

  //v1.01i9: not from a logic analyzer (its bulk IN is read by logic_analyzer.c)
  if(uh_dev == UH_DEV_FX2)
    return(0);

  UH_R8(UH_INDEX) = 2;

  csr = UH_R16(UH_RXCSR);

  if(csr & (UH_RXCSR_ERROR | UH_RXCSR_RXSTALL))
  {
    //Errors off, a new request below
    UH_R16(UH_RXCSR) = 0;
    uh_rx_pending = 0;

    glog_begin();
    glog_s("RX ERROR RXCSR=");
    glog_hex(csr, 4);
    glog_end();
  }
  else if(csr & UH_RXCSR_RXPKTRDY)
  {
    uint8 tmp[512];
    uint32 skip = (uh_dev == UH_DEV_FTDI) ? 2 : 0;   //v1.01g2: FTDI: 2 status bytes first
    uint32 i;

    n = UH_R16(UH_RXCOUNT);

    if(n > sizeof(tmp))
      n = sizeof(tmp);

    usb_read_from_fifo((void *)(UH_BASE + UH_FIFO(2)), tmp, n);

    n = (n > skip) ? (n - skip) : 0;

    if(n > size)
      n = size;

    for(i = 0; i < n; i++)
      buffer[i] = tmp[skip + i];

    uh_rx_count += n;

#if 0 //v1.01g3: a log line for every packet (PL2303 sends 1 byte per packet)
    if(n)
    {
      glog_begin();
      glog_s("RX ");
      glog_dec(n);
      glog_s(": ");
      glog_text(buffer, n);
      glog_s(" |");
      glog_hexbytes(buffer, n);
      glog_end();
    }
#endif
    //v1.01g3: collected into one log line until LF, 32 bytes or 20 ms without data
    for(i = 0; i < n; i++)
    {
      if(uh_rxl_n < sizeof(uh_rxl))
        uh_rxl[uh_rxl_n++] = buffer[i];

      if((buffer[i] == '\n') || (uh_rxl_n >= sizeof(uh_rxl)))
        uh_rx_log();
    }

    if(n)
      uh_rxl_t = timer0_get_ticks();

    //Packet taken (the rest of a too long packet is dropped)
    UH_R16(UH_RXCSR) = 0;
    uh_rx_pending = 0;
  }

  //v1.01g3: a collected answer without LF goes into the log after 20 ms without data
  if(uh_rxl_n && ((timer0_get_ticks() - uh_rxl_t) > 20))
    uh_rx_log();

  //Ask for the next packet; the controller repeats it until the device has data
  if(!uh_rx_pending)
  {
    UH_R16(UH_RXCSR) = UH_RXCSR_REQPKT;
    uh_rx_pending = 1;
  }

  UH_R8(UH_INDEX) = 0;

  return(n);
}

//==================================================================================================================================
//v1.01i9: logic analyzer (FX2 with fx2lafw) support: control transfers for logic_analyzer.c and a fast bulk IN capture
//straight into DRAM. Endpoint 2 of the controller (RX) with a double buffered 2 x 512 B FIFO and AutoReq: the next IN
//request goes out as soon as a packet is taken, so the device can send while the CPU copies the other buffer.
//==================================================================================================================================

#define UH_RXCSR_AUTOREQ     0x4000
#define UH_FIFOSZ_DPB        0x10           //double packet buffering

//Control transfer (logged); -1 when no device is ready or the transfer failed
int32 usb_host_ctrl(uint8 reqtype, uint8 request, uint16 value, uint16 index, uint8 *data, uint16 length)
{
  if(uh_state != UH_STATE_READY)
    return(-1);

  return(uh_control(reqtype, request, value, index, data, length));
}

//The same without the log line (for the start of a capture, where every microsecond counts)
int32 usb_host_ctrl_quiet(uint8 reqtype, uint8 request, uint16 value, uint16 index, uint8 *data, uint16 length)
{
  if(uh_state != UH_STATE_READY)
    return(-1);

  return(uh_control2(reqtype, request, value, index, data, length));
}

uint32 usb_host_vidpid(void)
{
  return((uh_vid << 16) | uh_pid);
}

uint32 usb_host_high_speed(void)
{
  return(uh_speed == 1);
}

uint32 usb_host_enum_count(void)
{
  return(uh_enum_count);
}

//Empty the RX FIFO (both buffers) and stop the requests (as Linux musb_h_flush_rxfifo)
static void uh_li_flush(void)
{
  UH_R16(UH_RXCSR) = UH_RXCSR_FLUSHFIFO | UH_RXCSR_RXPKTRDY;
  UH_R16(UH_RXCSR) = UH_RXCSR_FLUSHFIFO | UH_RXCSR_RXPKTRDY;
  UH_R16(UH_RXCSR) = 0;
}

//Bulk IN endpoint ep of the device on the controller's endpoint 2; clear_toggle after a new configuration only
void usb_host_bulk_in_open(uint32 ep, uint32 clear_toggle)
{
  UH_R8(UH_INDEX) = 2;

  UH_R16(UH_RXCSR)     = 0;
  UH_R8(UH_RXFUNCADDR) = UH_ADDR;
  UH_R8(UH_RXHUBADDR)  = 0;
  UH_R8(UH_RXHUBPORT)  = 0;
  UH_R16(UH_RXMAXP)    = (uh_speed == 1) ? 512 : 64;
  UH_R8(UH_RXTYPE)     = (uh_speed << 6) | (2 << 4) | (ep & 0x0F);
  UH_R8(UH_RXINTERVAL) = 0;                                  //NAK limit off
  UH_R8(UH_RXFIFOSZ)   = 6 | UH_FIFOSZ_DPB;                   //2 x 512 bytes
  UH_R16(UH_RXFIFOADD) = (64 + 512) / 8;                      //after the TX FIFO of uh_setup_bulk

  uh_li_flush();

  if(clear_toggle)
    UH_R16(UH_RXCSR) = UH_RXCSR_CLRDATATOG;

  UH_R16(UH_RXCSR) = 0;
  UH_R8(UH_INDEX)  = 0;

  uh_rx_pending = 0;
}

//The first IN request (before the device is told to start, so no time is lost after it)
void usb_host_bulk_in_arm(void)
{
  UH_R8(UH_INDEX) = 2;
  uh_li_flush();
  UH_R16(UH_RXCSR) = UH_RXCSR_AUTOREQ | UH_RXCSR_REQPKT;
  UH_R8(UH_INDEX) = 0;
}

//Read packets into buf until size bytes, an error, no data for first_ms at the start or idle_ms later.
//Nothing else is done meanwhile (the timer interrupt still runs). The requests stop at the end, the FIFO is emptied.
void usb_host_bulk_in_capture(uint8 *buf, uint32 size, uint32 first_ms, uint32 idle_ms, UH_CAPTURE *c)
{
  volatile uint32 *fifo = (volatile uint32 *)(UH_BASE + UH_FIFO(2));
  uint32 got = 0, n, words, t;
  uint16 csr;

  c->bytes   = 0;
  c->packets = 0;
  c->csr     = 0;
  c->reason  = UH_CAP_FULL;
  c->t_start = timer0_get_ticks();
  c->t_first = c->t_start;
  c->t_last  = c->t_start;

  if(uh_state != UH_STATE_READY)
  {
    c->reason = UH_CAP_ERROR;
    return;
  }

  UH_R8(UH_INDEX) = 2;

  while(got < size)
  {
    csr = UH_R16(UH_RXCSR);

    if(csr & UH_RXCSR_RXPKTRDY)
    {
      n = UH_R16(UH_RXCOUNT);

      //The rest of a packet that does not fit is dropped
      if(n > (size - got))
        n = size - got;

      if((((uint32)&buf[got]) & 3) == 0)
      {
        uint32 *d = (uint32 *)&buf[got];

        words = n >> 2;

        while(words >= 8)
        {
          d[0] = *fifo; d[1] = *fifo; d[2] = *fifo; d[3] = *fifo;
          d[4] = *fifo; d[5] = *fifo; d[6] = *fifo; d[7] = *fifo;
          d += 8;
          words -= 8;
        }

        while(words--)
          *d++ = *fifo;

        //Odd bytes of a short packet
        for(words = n & ~3; words < n; words++)
          buf[got + words] = *(volatile uint8 *)fifo;
      }
      else
      {
        usb_read_from_fifo((void *)fifo, &buf[got], n);
      }

      //Packet taken: the next request (AutoReq does it too, where the controller has it)
      UH_R16(UH_RXCSR) = UH_RXCSR_AUTOREQ | UH_RXCSR_REQPKT;

      t = timer0_get_ticks();

      if(!got)
        c->t_first = t;

      c->t_last = t;
      got += n;
      c->packets++;
    }
    else if(csr & (UH_RXCSR_ERROR | UH_RXCSR_RXSTALL))
    {
      c->csr    = csr;
      c->reason = UH_CAP_ERROR;
      break;
    }
    else
    {
      t = timer0_get_ticks();

      if(!got && ((t - c->t_start) > first_ms))
      {
        c->reason = UH_CAP_NODATA;
        break;
      }

      if(got && ((t - c->t_last) > idle_ms))
      {
        c->reason = UH_CAP_STOPPED;
        break;
      }
    }
  }

  //Requests off, FIFO empty
  uh_li_flush();
  UH_R8(UH_INDEX) = 0;

  c->bytes = got;
}

//v1.01j1: CSR0 of the last failed control transfer (bit 15 = timeout), for the log of the logic analyzer
uint32 usb_host_last_csr0(void)
{
  return(uh_last_csr0);
}

//v1.01j2: bulk IN into a ring buffer (logic analyzer trigger). Like usb_host_bulk_in_capture, but the data wraps around
//at size (a multiple of 512) and after every packet cb(pos, n, total) decides: 0 go on, 1 stop. c->bytes = all bytes
//received (more than size when it wrapped), the next write position is c->bytes % size.
void usb_host_bulk_in_ring(uint8 *buf, uint32 size, uint32 first_ms, uint32 idle_ms, UH_PACKET_CB cb, UH_CAPTURE *c)
{
  volatile uint32 *fifo = (volatile uint32 *)(UH_BASE + UH_FIFO(2));
  uint32 total = 0, pos = 0, n, k, words, t;
  uint16 csr;

  c->bytes   = 0;
  c->packets = 0;
  c->csr     = 0;
  c->reason  = UH_CAP_FULL;
  c->t_start = timer0_get_ticks();
  c->t_first = c->t_start;
  c->t_last  = c->t_start;

  if((uh_state != UH_STATE_READY) || !size)
  {
    c->reason = UH_CAP_ERROR;
    return;
  }

  UH_R8(UH_INDEX) = 2;

  while(1)
  {
    csr = UH_R16(UH_RXCSR);

    if(csr & UH_RXCSR_RXPKTRDY)
    {
      n = UH_R16(UH_RXCOUNT);
      k = n;

      //Wraps inside the packet (only short packets): the two parts one after the other
      if((pos + n) > size)
      {
        k = size - pos;
        usb_read_from_fifo((void *)fifo, &buf[pos], k);
        usb_read_from_fifo((void *)fifo, buf, n - k);
      }
      else if(((((uint32)&buf[pos]) | n) & 3) == 0)
      {
        uint32 *d = (uint32 *)&buf[pos];

        words = n >> 2;

        while(words >= 8)
        {
          d[0] = *fifo; d[1] = *fifo; d[2] = *fifo; d[3] = *fifo;
          d[4] = *fifo; d[5] = *fifo; d[6] = *fifo; d[7] = *fifo;
          d += 8;
          words -= 8;
        }

        while(words--)
          *d++ = *fifo;
      }
      else
      {
        usb_read_from_fifo((void *)fifo, &buf[pos], n);
      }

      UH_R16(UH_RXCSR) = UH_RXCSR_AUTOREQ | UH_RXCSR_REQPKT;

      t = timer0_get_ticks();

      if(!total)
        c->t_first = t;

      c->t_last = t;
      c->packets++;
      total += n;

      if(cb(pos, n, total))
        break;

      pos += n;

      if(pos >= size)
        pos -= size;
    }
    else if(csr & (UH_RXCSR_ERROR | UH_RXCSR_RXSTALL))
    {
      c->csr    = csr;
      c->reason = UH_CAP_ERROR;
      break;
    }
    else
    {
      t = timer0_get_ticks();

      if(!total && ((t - c->t_start) > first_ms))
      {
        c->reason = UH_CAP_NODATA;
        break;
      }

      if(total && ((t - c->t_last) > idle_ms))
      {
        c->reason = UH_CAP_STOPPED;
        break;
      }

      //The callback also sees the time without data (trigger wait limit)
      if(cb(pos, 0, total))
        break;
    }
  }

  uh_li_flush();
  UH_R8(UH_INDEX) = 0;

  c->bytes = total;
}
