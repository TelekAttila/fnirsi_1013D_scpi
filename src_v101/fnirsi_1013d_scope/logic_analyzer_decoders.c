//----------------------------------------------------------------------------------------------------------------------------------
//v1.01j4: logic analyzer decoders (moved here from logic_analyzer.c of j3). Independent of decoder.c (Dusan 13. 12.):
//decoder.c is not changed for the analyzer. Kept in step with the scope by hand (see HANDOFF_logic.md kap. 8):
//  - the protocol colours are the values of dec_colors[] of decoder.c,
//  - the chip files \chips\i2c\*.txt are read here too (NAME, SHORT, ADDR, ADDR2, AUTO, REGADDR, REG); a change of their
//    format must be made here and in decoder.c (i2cd_parse).
//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"
#include "logic_analyzer.h"
#include "generator.h"        //glog_*
#include "ff.h"
#include "variables.h"
#include "fnirsi_1013d_scope.h"

//v1.01l6: a sample read in place (la_sample of logic_analyzer.c is a call per sample, the decoders read every sample of
//the record: 2..3 times faster); the 8 / 16 channel test is a conditional load on ARM, the result is the same
static inline uint32 la_smp(uint32 i)
{
  return(la_got_wide ? ((const uint16 *)la_buf)[i] : la_buf[i]);
}

#define la_sample(i)    la_smp(i)     //v1.01l6: all la_sample calls of the decoders below

//Protocol colours as in the scope (decoder.c dec_colors[]: I2C, UART, SPI, 1-Wire, LIN, CAN, DMX, WS2812, IR)
static const uint32 la_dec_colors[LA_PROTOCOLS] =
{
  ORANGE_COLOR, 0x0060B0FF, 0x0040C040, 0x00C080FF, 0x0000C0C0, 0x00E0D040, 0x00FF70B0, 0x00B0F060, 0x00F08060
};

uint32 la_proto_color(uint32 p)
{
  return(la_dec_colors[p % LA_PROTOCOLS]);
}

//----------------------------------------------------------------------------------------------------------------------------------
//I2C chips from \chips\i2c\*.txt: name, address (range), register names

#define LA_CHIPS        48
#define LA_CHIP_REGS    64
#define LA_REG_NAME     18

typedef struct
{
  char   shortn[12];
  uint8  lo, hi, lo2, hi2, have2, autoon, regaddr, nregs;
  uint8  reg[LA_CHIP_REGS];
  char   rname[LA_CHIP_REGS][LA_REG_NAME];
  char   file[16];                //v1.01j6: its file in \chips\i2c (names from the List)
} LA_CHIP;

static LA_CHIP la_chips[LA_CHIPS];
static uint32  la_nchips = 0;
static uint32  la_chips_loaded = 0;
static char    la_chip_file[2048];

static uint32 la_hexval(const char *s, uint32 *v)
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

static uint32 la_key(const char *line, const char *key)
{
  while(*key && (*line == *key))
  {
    line++;
    key++;
  }

  return(!*key && (*line == '='));
}

static void la_copyn(char *d, const char *s, uint32 size)
{
  uint32 i;

  for(i = 0; (i < (size - 1)) && s[i] && (s[i] != ',') && (s[i] != '\r') && (s[i] != '\n'); i++)
    d[i] = s[i];

  d[i] = 0;
}

//One file into la_chips (1 = taken: it has a NAME / SHORT and an ADDR)
static uint32 la_chip_parse(char *t)
{
  LA_CHIP *c = &la_chips[la_nchips];
  char    *line, *v, *q;
  uint32   x, haveaddr = 0, havename = 0;

  c->shortn[0] = 0;
  c->lo = c->hi = c->lo2 = c->hi2 = 0;
  c->have2 = 0;
  c->autoon = 1;
  c->regaddr = 1;
  c->nregs = 0;

  while(*t)
  {
    line = t;

    while(*t && (*t != '\n') && (*t != '\r'))
      t++;

    while((*t == '\n') || (*t == '\r'))
      *t++ = 0;

    while(*line == ' ')
      line++;

    if((*line == '#') || !*line)
      continue;

    for(v = line; *v && (*v != '='); v++);

    if(!*v)
      continue;

    v++;

    if(la_key(line, "SHORT"))
    {
      la_copyn(c->shortn, v, sizeof(c->shortn));
      havename = 1;
    }
    else if(la_key(line, "NAME") && !c->shortn[0])
    {
      la_copyn(c->shortn, v, sizeof(c->shortn));
      havename = 1;
    }
    else if(la_key(line, "ADDR") || la_key(line, "ADDR2"))
    {
      uint32 two = (line[4] == '2');

      if(!la_hexval(v, &x))
        continue;

      for(q = v; *q && (*q != '-'); q++);

      if(two)
      {
        c->lo2 = c->hi2 = x & 0x7F;
        c->have2 = 1;

        if((*q == '-') && la_hexval(q + 1, &x))
          c->hi2 = x & 0x7F;
      }
      else
      {
        c->lo = c->hi = x & 0x7F;
        haveaddr = 1;

        if((*q == '-') && la_hexval(q + 1, &x))
          c->hi = x & 0x7F;
      }
    }
    else if(la_key(line, "AUTO"))
    {
      la_hexval(v, &x);
      c->autoon = (x != 0);
    }
    else if(la_key(line, "REGADDR"))
    {
      la_hexval(v, &x);
      c->regaddr = x;
    }
    else if(la_key(line, "REG") && (c->nregs < LA_CHIP_REGS))
    {
      if(!la_hexval(v, &x))
        continue;

      for(q = v; *q && (*q != ','); q++);

      if(!*q)
        continue;

      c->reg[c->nregs] = x;
      la_copyn(c->rname[c->nregs], q + 1, LA_REG_NAME);
      c->nregs++;
    }
  }

  return(havename && haveaddr);
}

void la_chips_load(void)
{
  DIR     dir;
  FILINFO fno;
  FIL     fp;
  UINT    br;
  char    path[48], *p;
  uint32  len;

  la_nchips = 0;
  la_chips_loaded = 1;

  if(f_opendir(&dir, "\\chips\\i2c") != FR_OK)
    return;

  while((la_nchips < LA_CHIPS) && (f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    if(fno.fattrib & AM_DIR)
      continue;

    len = la_len(fno.fname);

    if((len < 5) || (len > 30) || (fno.fname[len - 4] != '.') || ((fno.fname[len - 3] | 0x20) != 't') || ((fno.fname[len - 2] | 0x20) != 'x') ||
       ((fno.fname[len - 1] | 0x20) != 't'))
      continue;

    //README.txt is not a chip
    if(((fno.fname[0] | 0x20) == 'r') && ((fno.fname[1] | 0x20) == 'e') && ((fno.fname[2] | 0x20) == 'a') && ((fno.fname[3] | 0x20) == 'd'))
      continue;

    p = la_cat(path, "\\chips\\i2c\\");
    la_cat(p, fno.fname);

    if(f_open(&fp, path, FA_READ) != FR_OK)
      continue;

    br = 0;

    if(f_read(&fp, la_chip_file, sizeof(la_chip_file) - 1, &br) != FR_OK)
      br = 0;

    f_close(&fp);
    la_chip_file[br] = 0;

    if(br && la_chip_parse(la_chip_file))
    {
      la_copyn(la_chips[la_nchips].file, fno.fname, sizeof(la_chips[0].file));     //v1.01j6
      la_nchips++;
    }
  }

  f_closedir(&dir);

  glog_begin();
  glog_s("I2C chips from \\chips\\i2c: ");
  glog_dec(la_nchips);
  glog_end();
}

//The chip at a 7 bit address (AUTO=1 chips, the narrowest range wins), -1 none
//v1.01j8: the Chip choice of the List as the scope: 0 Auto (by the address), 1 Off, 2.. one chip of \\chips\\i2c
uint32 la_chip_choice = 0;

uint32 la_chip_count(void)
{
  if(!la_chips_loaded)
    la_chips_load();

  return(la_nchips);
}

const char *la_chip_short_of(uint32 i)
{
  return((i < la_nchips) ? la_chips[i].shortn : "");
}

static int32 la_chip_for(uint32 dev)
{
  int32  best = -1;
  uint32 i, w, bw = 0x100;

  if(!la_chips_loaded)
    la_chips_load();

  //v1.01j8: Off, or the one chosen chip (when the address is its)
  if(la_chip_choice == 1)
    return(-1);

  if(la_chip_choice >= 2)
  {
    i = la_chip_choice - 2;

    if((i < la_nchips) && (((dev >= la_chips[i].lo) && (dev <= la_chips[i].hi)) ||
                           (la_chips[i].have2 && (dev >= la_chips[i].lo2) && (dev <= la_chips[i].hi2))))
      return((int32)i);

    return(-1);
  }

  for(i = 0; i < la_nchips; i++)
  {
    LA_CHIP *c = &la_chips[i];

    if(!c->autoon)
      continue;

    if((dev >= c->lo) && (dev <= c->hi))
      w = c->hi - c->lo;
    else if(c->have2 && (dev >= c->lo2) && (dev <= c->hi2))
      w = c->hi2 - c->lo2;
    else
      continue;

    if(w < bw)
    {
      bw = w;
      best = (int32)i;
    }
  }

  return(best);
}

const char *la_chip_name(uint32 dev)
{
  int32 i = la_chip_for(dev);

  return((i >= 0) ? la_chips[i].shortn : 0);
}

//v1.01j6: name of a register from the List (as the scope's Edit name): the line REG=rr,name in the file of the chip
//(\chips\i2c\<file>, or a new u<AA>.txt as decoder.c makes it); name 0 = delete the line. 1 = written.
static char la_chip_out[2304];

uint32 la_chip_reg_write(uint32 dev, uint32 reg, const char *name)
{
  static const char hx[] = "0123456789ABCDEF";
  FIL     f;
  UINT    br = 0, bw;
  char    path[48], *o = la_chip_out, *l, *e, *p;
  int32   ci = la_chip_for(dev);
  uint32  k;

  p = la_cat(path, "\\chips\\i2c\\");

  if(ci >= 0)
    la_cat(p, la_chips[ci].file);
  else
  {
    *p++ = 'u';
    *p++ = hx[(dev >> 4) & 7];
    *p++ = hx[dev & 15];
    la_cat(p, ".txt");
  }

  la_chip_file[0] = 0;

  if(f_open(&f, path, FA_READ) == FR_OK)
  {
    if(f_read(&f, la_chip_file, sizeof(la_chip_file) - 1, &br) != FR_OK)
      br = 0;

    f_close(&f);
  }

  la_chip_file[br] = 0;

  //A new file: the head as decoder.c writes it
  if(!br)
  {
    o = la_cat(o, "# v1.01j6: made from the List of the logic analyzer\r\nNAME=User chip 0x");
    *o++ = hx[(dev >> 4) & 7];
    *o++ = hx[dev & 15];
    o = la_cat(o, "\r\nSHORT=U");
    *o++ = hx[(dev >> 4) & 7];
    *o++ = hx[dev & 15];
    o = la_cat(o, "\r\nADDR=");
    *o++ = hx[(dev >> 4) & 7];
    *o++ = hx[dev & 15];
    o = la_cat(o, "\r\nAUTO=1\r\nREGADDR=1\r\n");
  }

  //The lines without the one of this register
  for(l = la_chip_file; *l; l = e)
  {
    uint32 v;

    for(e = l; *e && (*e != '\n'); e++);

    if(*e)
      e++;

    if((l[0] == 'R') && (l[1] == 'E') && (l[2] == 'G') && (l[3] == '=') && la_hexval(l + 4, &v) && (v == reg))
      continue;

    for(k = 0; (l + k) < e; k++)
      if(o < (la_chip_out + sizeof(la_chip_out) - 64))
        *o++ = l[k];
  }

  //The register line (with a line end before it when the file has none at its end)
  if(name && name[0])
  {
    if((o > la_chip_out) && (o[-1] != '\n'))
      o = la_cat(o, "\r\n");

    o = la_cat(o, "REG=");
    *o++ = hx[(reg >> 4) & 15];
    *o++ = hx[reg & 15];
    *o++ = ',';
    o = la_cat(o, name);
    o = la_cat(o, ",HEX\r\n");
  }

  f_mkdir("\\chips");
  f_mkdir("\\chips\\i2c");

  if(f_open(&f, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
    return(0);

  bw = 0;
  f_write(&f, la_chip_out, o - la_chip_out, &bw);
  f_close(&f);

  glog_begin();
  glog_s(name ? "Name written: " : "Name deleted: ");
  glog_s(path);
  glog_end();

  la_chips_load();

  return(bw == (UINT)(o - la_chip_out));
}


//==================================================================================================================================
//v1.01j7: names of the other protocols from the files the scope uses (the same formats, read here, decoder.c unchanged):
//  LIN  \chips\lin\*.txt   ID=hh,name      (user.txt: names from the List)
//  CAN  \chips\can\*.txt   ID=hhh,name
//  1-Wire \chips\ow\*.txt  CMD=hh,name     (function commands)
//  SPI  \chips\spi\*.txt   CMD=hh,name     (the first byte after CS)
//  IR   \ir_remotes\*.txt  ADDR=hh, KEY=hh,name
//The first file with the code wins (user.txt first for LIN / CAN, as the names from the List).

#define LA_NAMES        384

typedef struct
{
  uint32 code;
  uint16 addr;                    //IR: the address of the remote
  char   name[LA_REG_NAME];
} LA_NAME;

static LA_NAME la_names[LA_NAMES];
static uint32  la_nnames      = 0;
static int32   la_names_proto = -1;

//IR: the file of each address (for Edit name)
#define LA_IR_FILES     32
static uint16 la_ir_addr[LA_IR_FILES];
static char   la_ir_file[LA_IR_FILES][16];
static uint32 la_ir_n = 0;

static void la_names_file(const char *path, const char *key, uint32 ir, uint32 fi)
{
  FIL    f;
  UINT   br = 0;
  char  *t, *l, *v, *q;
  uint32 x, addr = 0, kl = la_len(key);

  if(f_open(&f, path, FA_READ) != FR_OK)
    return;

  if(f_read(&f, la_chip_file, sizeof(la_chip_file) - 1, &br) != FR_OK)
    br = 0;

  f_close(&f);
  la_chip_file[br] = 0;

  for(t = la_chip_file; *t; )
  {
    l = t;

    while(*t && (*t != '\n') && (*t != '\r'))
      t++;

    while((*t == '\n') || (*t == '\r'))
      *t++ = 0;

    if(ir && la_key(l, "ADDR"))
    {
      la_hexval(l + 5, &addr);

      if((fi != 0xFFFF) && (la_ir_n < LA_IR_FILES))
      {
        la_ir_addr[la_ir_n] = addr;
        la_copyn(la_ir_file[la_ir_n], path + 12, 16);     //without \ir_remotes\ (12 characters)
        la_ir_n++;
      }

      continue;
    }

    if(!la_key(l, key) || (la_nnames >= LA_NAMES))
      continue;

    v = l + kl + 1;

    if(!la_hexval(v, &x))
      continue;

    for(q = v; *q && (*q != ','); q++);

    if(!*q)
      continue;

    la_names[la_nnames].code = x;
    la_names[la_nnames].addr = addr;
    la_copyn(la_names[la_nnames].name, q + 1, LA_REG_NAME);
    la_nnames++;
  }
}

static void la_names_dir(const char *folder, const char *key, uint32 ir)
{
  DIR     dir;
  FILINFO fno;
  char    path[48], *p;
  uint32  len, pass;

  //user.txt first, then the others
  for(pass = 0; pass < 2; pass++)
  {
    if(f_opendir(&dir, folder) != FR_OK)
      return;

    while((f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
    {
      uint32 user = ((fno.fname[0] | 0x20) == 'u') && ((fno.fname[1] | 0x20) == 's') && ((fno.fname[2] | 0x20) == 'e') && ((fno.fname[3] | 0x20) == 'r');

      len = la_len(fno.fname);

      if((fno.fattrib & AM_DIR) || (len < 5) || (len > 30) || ((fno.fname[len - 3] | 0x20) != 't') || (user != !pass) ||
         ((fno.fname[0] | 0x20) == 'r' && (fno.fname[1] | 0x20) == 'e' && (fno.fname[2] | 0x20) == 'a'))
        continue;

      p = la_cat(la_cat(path, folder), "\\");
      la_cat(p, fno.fname);
      la_names_file(path, key, ir, ir ? 0 : 0xFFFF);
    }

    f_closedir(&dir);
  }
}

//Load the names of the protocol (once per protocol, again after Edit name)
void la_names_load(uint32 force)
{
  if(!force && (la_names_proto == (int32)la_proto))
    return;

  la_nnames = 0;
  la_ir_n = 0;
  la_names_proto = la_proto;

  switch(la_proto)
  {
    case LA_PROTO_LIN:   la_names_dir("\\chips\\lin", "ID", 0);  break;
    case LA_PROTO_CAN:   la_names_dir("\\chips\\can", "ID", 0);  break;
    case LA_PROTO_1WIRE: la_names_dir("\\chips\\ow", "CMD", 0);  break;
    case LA_PROTO_SPI:   la_names_dir("\\chips\\spi", "CMD", 0); break;
    case LA_PROTO_IR:    la_names_dir("\\ir_remotes", "KEY", 1);  break;
    default:             return;
  }

  glog_begin();
  glog_s("Names for ");
  glog_s(la_proto_name(la_proto));
  glog_s(": ");
  glog_dec(la_nnames);
  glog_end();
}

//Name of a code (IR: of the remote with this address), 0 none
const char *la_name_of(uint32 code, uint32 addr)
{
  uint32 i;

  la_names_load(0);

  for(i = 0; i < la_nnames; i++)
    if((la_names[i].code == code) && ((la_proto != LA_PROTO_IR) || (la_names[i].addr == addr)))
      return(la_names[i].name);

  return(0);
}

//The line key=code,name in a file: replaced, deleted (name 0) or added; a new file gets head first. 1 = written
static uint32 la_key_write(const char *path, const char *head, const char *key, uint32 code, uint32 digits, const char *name)
{
  static const char hx[] = "0123456789ABCDEF";
  FIL    f;
  UINT   br = 0, bw = 0;
  char  *o = la_chip_out, *l, *e;
  uint32 kl = la_len(key), v, k;
  int32  d;

  if(f_open(&f, path, FA_READ) == FR_OK)
  {
    if(f_read(&f, la_chip_file, sizeof(la_chip_file) - 1, &br) != FR_OK)
      br = 0;

    f_close(&f);
  }

  la_chip_file[br] = 0;

  if(!br)
    o = la_cat(o, head);

  for(l = la_chip_file; *l; l = e)
  {
    for(e = l; *e && (*e != '\n'); e++);

    if(*e)
      e++;

    if(la_key(l, key) && la_hexval(l + kl + 1, &v) && (v == code))
      continue;

    for(k = 0; (l + k) < e; k++)
      if(o < (la_chip_out + sizeof(la_chip_out) - 64))
        *o++ = l[k];
  }

  if(name && name[0])
  {
    if((o > la_chip_out) && (o[-1] != '\n'))
      o = la_cat(o, "\r\n");

    o = la_cat(la_cat(o, key), "=");

    for(d = (int32)digits - 1; d >= 0; d--)
      *o++ = hx[(code >> (4 * d)) & 15];

    *o++ = ',';
    o = la_cat(la_cat(o, name), "\r\n");
  }

  if(f_open(&f, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
    return(0);

  f_write(&f, la_chip_out, o - la_chip_out, &bw);
  f_close(&f);

  glog_begin();
  glog_s(name ? "Name written: " : "Name deleted: ");
  glog_s(path);
  glog_end();

  la_names_load(1);

  return(bw == (UINT)(o - la_chip_out));
}

//Edit name of a LIN / CAN ID (user.txt as the scope writes it) or an IR key (the file of the remote, or a new one as
//the scope makes it: "nec<addr>.txt"); name 0 = delete
uint32 la_name_write(uint32 code, uint32 addr, const char *name)
{
  static const char hx[] = "0123456789ABCDEF";
  char   path[48], head[200], *p;
  uint32 i;

  if(la_proto == LA_PROTO_LIN)
  {
    f_mkdir("\\chips");
    f_mkdir("\\chips\\lin");
    return(la_key_write("\\chips\\lin\\user.txt", "# v1.01j7: made from the List of the logic analyzer\r\nNAME=User LIN IDs\r\nSHORT=USERLIN\r\nCAT=User\r\n",
                        "ID", code, 2, name));
  }

  if(la_proto == LA_PROTO_CAN)
  {
    f_mkdir("\\chips");
    f_mkdir("\\chips\\can");
    return(la_key_write("\\chips\\can\\user.txt", "# v1.01j7: made from the List of the logic analyzer\r\nNAME=User CAN IDs\r\nSHORT=USERCAN\r\n",
                        "ID", code, (code > 0x7FF) ? 8 : 3, name));
  }

  if(la_proto == LA_PROTO_IR)
  {
    la_names_load(0);
    p = la_cat(path, "\\ir_remotes\\");

    for(i = 0; (i < la_ir_n) && (la_ir_addr[i] != addr); i++);

    if(i < la_ir_n)
      la_cat(p, la_ir_file[i]);
    else
    {
      p = la_cat(p, "nec");
      *p++ = hx[(addr >> 12) & 15];
      *p++ = hx[(addr >> 8) & 15];
      *p++ = hx[(addr >> 4) & 15];
      *p++ = hx[addr & 15];
      la_cat(p, ".txt");
    }

    p = la_cat(head, "# v1.01j7: made from the List of the logic analyzer\r\nNAME=NEC 0x");
    p = la_cathex(p, addr, (addr > 0xFF) ? 4 : 2);
    p = la_cat(p, "\r\nSHORT=NEC");
    p = la_cathex(p, addr, (addr > 0xFF) ? 4 : 2);
    p = la_cat(p, "\r\nCAT=User\r\nPROTO=NEC\r\nADDR=");
    p = la_cathex(p, addr, (addr > 0xFF) ? 4 : 2);
    la_cat(p, "\r\n");

    f_mkdir("\\ir_remotes");
    return(la_key_write(path, head, "KEY", code, 2, name));
  }

  return(0);
}

//Register name of the chip at dev, 0 none
const char *la_chip_reg(uint32 dev, uint32 reg)
{
  int32  i = la_chip_for(dev);
  uint32 k;

  if((i < 0) || !la_chips[i].regaddr)
    return(0);

  for(k = 0; k < la_chips[i].nregs; k++)
    if(la_chips[i].reg[k] == reg)
      return(la_chips[i].rname[k]);

  return(0);
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01j3: decoding of the record (j4: in this file). decoder.c works on the two analog channels of the scope (16382 samples, the scope's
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

//v1.01j6
uint32 la_lin_baud  = 3;        //19200
uint32 la_can_baud  = 3;        //500 kbit/s
uint32 la_fmt_addr  = 0;
const uint32 la_lin_bauds[LA_LIN_BAUDS] = { 2400, 9600, 10400, 19200, 20000 };
const uint32 la_can_bauds[LA_CAN_BAUDS] = { 50000, 125000, 250000, 500000, 800000, 1000000 };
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


//==================================================================================================================================
//v1.01j6: 1-Wire, LIN, CAN, DMX, WS2812, IR (NEC)

//Level of channel ch at sample i
static uint32 la_lv(uint32 i, uint32 ch)
{
  return((la_sample(i) >> ch) & 1);
}

//Next sample >= i where the channel is at level lv, n when none
static uint32 la_find(uint32 i, uint32 n, uint32 ch, uint32 lv)
{
  while((i < n) && (la_lv(i, ch) != lv))
    i++;

  return(i);
}

//1-Wire: reset (low >= 480 us), presence (low 60..240 us after it), bits by the length of the low pulse (< 15 us = 1)
static void la_dec_ow(uint32 ch)
{
  uint32 n = la_samples(), i = 0, s, e, rate = la_got_rate, bits = 0, byte = 0, bstart = 0, after_reset = 0;
  float  us;

  while(1)
  {
    s = la_find(i, n, ch, 0);       //falling edge

    if(s >= n)
      break;

    e = la_find(s, n, ch, 1);       //rising edge

    if(e >= n)
      break;

    us = ((float)(e - s) * 1000000.0f) / (float)rate;

    if(us >= 480.0f)
    {
      la_ev_add(LA_EVT_RESET, 0, s, e, 0, 0, 0);
      bits = 0;
      after_reset = 1;
    }
    else if(after_reset && (us >= 60.0f))
    {
      la_ev_add(LA_EVT_PRESENCE, 0, s, e, 0, 0, 0);
      after_reset = 0;
    }
    else
    {
      after_reset = 0;

      if(!bits)
      {
        bstart = s;
        byte = 0;
      }

      if(us < 15.0f)
        byte |= 1 << bits;

      if(++bits == 8)
      {
        la_ev_add(LA_EVT_DATA, 0, bstart, e, byte, 0, 0);
        bits = 0;
      }
    }

    i = e;
  }
}

//One UART frame starting at sample s (start bit), 8 data bits LSB first, stop bits; the byte, *end the last sample,
//*ferr 1 when the (first) stop bit is low
static uint32 la_frame(uint32 s, uint32 n, uint32 ch, float spb, uint32 *end, uint32 *ferr)
{
  float  t = (float)s + (spb * 1.5f);
  uint32 k, v = 0;

  for(k = 0; k < 8; k++, t += spb)
    if(((uint32)t < n) && la_lv((uint32)t, ch))
      v |= 1 << k;

  *ferr = ((uint32)t < n) ? !la_lv((uint32)t, ch) : 0;
  *end  = ((uint32)(t + (spb * 0.5f)) < n) ? (uint32)(t + (spb * 0.5f)) : (n - 1);

  return(v);
}

//LIN: break (low >= 11 bits), sync 0x55, protected ID, data, checksum (classic or enhanced, both are tried)
static void la_dec_lin(uint32 ch)
{
  uint32 n = la_samples(), i = 0, s, e, v, fe, end, idx = 0, id = 0, sum, sumc, nd = 0;
  uint8  d[9];
  float  spb = (float)la_got_rate / (float)la_lin_bauds[la_lin_baud % LA_LIN_BAUDS];

  if(spb < 3.0f)
  {
    la_ev_add(LA_EVT_ERROR, 0, 0, 0, 0, 0, LA_EVF_SLOW);
    return;
  }

  while(1)
  {
    s = la_find(i, n, ch, 0);

    if(s >= n)
      break;

    e = la_find(s, n, ch, 1);

    if(e >= n)
      break;

    //Break
    if((float)(e - s) >= (spb * 11.0f))
    {
      la_ev_add(LA_EVT_BREAK, 0, s, e, 0, 0, 0);
      idx = 1;
      nd = 0;
      i = e;
      continue;
    }

    v = la_frame(s, n, ch, spb, &end, &fe);

    if(idx == 1)
      la_ev_add(LA_EVT_SYNC, 0, s, end, v, 0, ((v != 0x55) || fe) ? LA_EVF_FRAME : 0);
    else if(idx == 2)
    {
      uint32 p0 = ((v ^ (v >> 1) ^ (v >> 2) ^ (v >> 4)) & 1), p1 = (~((v >> 1) ^ (v >> 3) ^ (v >> 4) ^ (v >> 5)) & 1);

      id = v & 0x3F;
      la_ev_add(LA_EVT_PID, 0, s, end, v, id, ((((v >> 6) & 1) != p0) || (((v >> 7) & 1) != p1) || fe) ? LA_EVF_PARITY : 0);
    }
    else
    {
      //Data or the checksum: a byte that is the checksum of the bytes before it (classic or enhanced) ends the frame
      uint32 k;

      for(sum = 0, k = 0; k < nd; k++)
      {
        sum += d[k];

        if(sum > 0xFF)
          sum -= 0xFF;
      }

      sumc = (~sum) & 0xFF;
      sum += (idx > 2) ? ((id | (((id ^ (id >> 1) ^ (id >> 2) ^ (id >> 4)) & 1) << 6) | ((~((id >> 1) ^ (id >> 3) ^ (id >> 4) ^ (id >> 5)) & 1) << 7)) & 0xFF) : 0;

      if(sum > 0xFF)
        sum -= 0xFF;

      sum = (~sum) & 0xFF;

      if(nd && ((v == sum) || (v == sumc)))
      {
        la_ev_add(LA_EVT_CRC, 0, s, end, v, 0, fe ? LA_EVF_FRAME : 0);
        idx = 0;
        nd = 0;
        i = end;
        continue;
      }

      if(nd < 9)
        d[nd++] = v;

      la_ev_add(LA_EVT_DATA, 0, s, end, v, 0, (fe ? LA_EVF_FRAME : 0) | ((nd == 9) ? LA_EVF_CRC : 0));
    }

    if(idx)
      idx++;

    i = end;
  }
}

//CAN (RX of a transceiver, dominant = 0): SOF after >= 11 recessive bits, bit stuffing, standard / extended ID, RTR,
//DLC, data, CRC15, ACK; the bit time is synchronised on every recessive -> dominant edge
static uint32 la_can_crc(uint32 crc, uint32 bit)
{
  uint32 nxt = bit ^ ((crc >> 14) & 1);

  crc = (crc << 1) & 0x7FFF;

  if(nxt)
    crc ^= 0x4599;

  return(crc);
}

static void la_dec_can(uint32 ch)
{
  uint32 n = la_samples(), i = 0, s, k, b, prev, same, cnt, nbits, crc, crcf, v, id, idh, ext, rtr, dlc, nd, f;
  uint32 bits[160], pos[160];
  float  spb = (float)la_got_rate / (float)la_can_bauds[la_can_baud % LA_CAN_BAUDS], t;

  if(spb < 4.0f)
  {
    la_ev_add(LA_EVT_ERROR, 0, 0, 0, 0, 0, LA_EVF_SLOW);
    return;
  }

  while(i < n)
  {
    //Idle: 11 recessive bits, then SOF (falling edge)
    s = la_find(i, n, ch, 1);
    k = la_find(s, n, ch, 0);

    if(k >= n)
      break;

    if((float)(k - s) < (spb * 10.5f))
    {
      i = k + 1;
      continue;
    }

    s = k;

    //Read bits with stuffing, resync on falling edges
    t = (float)s + (spb * 0.5f);
    nbits = 0;
    prev = 2;
    same = 0;
    cnt = 0;
    crc = 0;

    while((nbits < 160) && ((uint32)t < n))
    {
      uint32 j = (uint32)t;

      b = la_lv(j, ch);

      //Resync: a falling edge in the last half bit moves the sample point
      if(prev == 1)
      {
        uint32 e2;

        for(e2 = (uint32)(t - (spb * 0.5f)); (e2 < j) && la_lv(e2, ch); e2++);

        if((e2 < j) && !b)
          t = (float)e2 + (spb * 0.5f), j = (uint32)t, b = la_lv(j, ch);
      }

      //Stuff bit after 5 equal bits (not counted)
      if(same == 5)
      {
        same = 1;
        prev = b;
        t += spb;
        continue;
      }

      same = (b == prev) ? (same + 1) : 1;
      prev = b;

      bits[nbits] = b;
      pos[nbits]  = j;
      nbits++;
      t += spb;

      //Enough for the frame: the length is known after the DLC
      if(nbits == 19)
      {
        cnt = bits[13] ? 0 : 1;     //IDE 0: standard
      }

      if(nbits > 19)
      {
        ext = bits[13];
        dlc = ext ? 0 : ((bits[15] << 3) | (bits[16] << 2) | (bits[17] << 1) | bits[18]);

        if(ext && (nbits >= 39))
          dlc = (bits[35] << 3) | (bits[36] << 2) | (bits[37] << 1) | bits[38];

        rtr = ext ? bits[32] : bits[12];

        if(dlc > 8)
          dlc = 8;

        //SOF .. CRC: standard 19 + data + 15, extended 39 + data + 15
        f = (ext ? 39 : 19) + (rtr ? 0 : (dlc * 8)) + 15;

        if((ext && (nbits < 39)))
          continue;

        if(nbits >= f)
          break;
      }
    }

    (void)cnt;

    if(nbits < 20)
    {
      i = s + 1;
      continue;
    }

    ext = bits[13];
    id  = 0;

    for(k = 1; k <= 11; k++)
      id = (id << 1) | bits[k];

    idh = 0;

    if(ext)
    {
      for(k = 14; k <= 31; k++)
        id = (id << 1) | bits[k];

      rtr = bits[32];
      k = 35;
    }
    else
    {
      rtr = bits[12];
      k = 15;
    }

    dlc = (bits[k] << 3) | (bits[k + 1] << 2) | (bits[k + 2] << 1) | bits[k + 3];
    k += 4;
    nd = rtr ? 0 : ((dlc > 8) ? 8 : dlc);

    if((k + (nd * 8) + 15) > nbits)
    {
      i = pos[nbits - 1] + 1;
      continue;
    }

    idh = id >> 16;
    la_ev_add(LA_EVT_CANID, 0, s, pos[k - 1], id & 0xFFFF, idh | (dlc << 12), (ext ? LA_EVF_EXT : 0) | (rtr ? LA_EVF_RTR : 0));

    for(cnt = 0; cnt < nd; cnt++)
    {
      for(v = 0, b = 0; b < 8; b++)
        v = (v << 1) | bits[k + b];

      la_ev_add(LA_EVT_DATA, 0, pos[k], pos[k + 7], v, 0, 0);
      k += 8;
    }

    //CRC over SOF .. data
    for(crc = 0, b = 0; b < k; b++)
      crc = la_can_crc(crc, bits[b]);

    for(crcf = 0, b = 0; b < 15; b++)
      crcf = (crcf << 1) | bits[k + b];

    k += 15;

    //ACK slot: the bit after the CRC delimiter, dominant when a node acknowledged
    {
      uint32 ack = (uint32)((float)pos[k - 1] + (spb * 2.0f));
      uint32 nack = (ack < n) ? la_lv(ack, ch) : 1;

      la_ev_add(LA_EVT_CRC, 0, pos[k - 15], pos[k - 1], crcf, 0, ((crcf != crc) ? LA_EVF_CRC : 0) | (nack ? LA_EVF_NACK : 0));
    }

    i = pos[k - 1] + (uint32)(spb * 9.0f);
  }
}

//DMX512: break (low >= 88 us), slots at 250 kbit/s 8N2 (slot 0 = start code)
static void la_dec_dmx(uint32 ch)
{
  uint32 n = la_samples(), i = 0, s, e, v, fe, end, slot = 0, inpkt = 0;
  float  spb = (float)la_got_rate / 250000.0f;

  if(spb < 3.0f)
  {
    la_ev_add(LA_EVT_ERROR, 0, 0, 0, 0, 0, LA_EVF_SLOW);
    return;
  }

  while(1)
  {
    s = la_find(i, n, ch, 0);

    if(s >= n)
      break;

    e = la_find(s, n, ch, 1);

    if(e >= n)
      break;

    if((float)(e - s) >= ((float)la_got_rate * 0.000088f))
    {
      la_ev_add(LA_EVT_BREAK, 0, s, e, 0, 0, 0);
      slot = 0;
      inpkt = 1;
      i = e;
      continue;
    }

    if(!inpkt)
    {
      i = e;
      continue;
    }

    v = la_frame(s, n, ch, spb, &end, &fe);
    la_ev_add(LA_EVT_SLOT, 0, s, end, v, slot, fe ? LA_EVF_FRAME : 0);
    slot++;
    i = end;

    if(la_ev_full)
      break;
  }
}

//WS2812: high 0.4 us = 0, 0.8 us = 1 (threshold 0.6 us), 24 bits G R B per LED, reset = low > 50 us
static void la_dec_ws(uint32 ch)
{
  uint32 n = la_samples(), i = 0, s, e, bits = 0, v = 0, start = 0, led = 0;
  float  thr = (float)la_got_rate * 0.0000006f, rst = (float)la_got_rate * 0.00005f;

  if((float)la_got_rate < 4000000.0f)
  {
    la_ev_add(LA_EVT_ERROR, 0, 0, 0, 0, 0, LA_EVF_SLOW);
    return;
  }

  while(1)
  {
    s = la_find(i, n, ch, 1);

    if(s >= n)
      break;

    //Reset before this pulse
    if(i && ((float)(s - i) > rst))
    {
      bits = 0;
      led = 0;
    }

    e = la_find(s, n, ch, 0);

    if(e >= n)
      break;

    if(!bits)
    {
      start = s;
      v = 0;
    }

    v = (v << 1) | (((float)(e - s) > thr) ? 1 : 0);

    if(++bits == 24)
    {
      la_ev_add(LA_EVT_LED, led & 0xFF, start, e, (v >> 8) & 0xFFFF, v & 0xFF, 0);
      led++;
      bits = 0;
    }

    i = e;
  }
}

//IR, NEC on a receiver output (active low): 9 ms low + 4.5 ms high, 32 bits (562 us low, 562 / 1687 us high),
//repeat 9 ms + 2.25 ms
static void la_dec_ir(uint32 ch)
{
  uint32 n = la_samples(), i = 0, s, e, k, v, q, b;
  float  us = 1000000.0f / (float)la_got_rate, lo, hi;

  while(1)
  {
    s = la_find(i, n, ch, 0);

    if(s >= n)
      break;

    e = la_find(s, n, ch, 1);

    if(e >= n)
      break;

    lo = (float)(e - s) * us;
    q  = la_find(e, n, ch, 0);
    hi = (float)(q - e) * us;
    i  = e;

    if((lo < 8000.0f) || (lo > 10000.0f))
      continue;

    //Repeat
    if((hi > 1800.0f) && (hi < 2800.0f))
    {
      la_ev_add(LA_EVT_IRREP, 0, s, q, 0, 0, 0);
      i = q;
      continue;
    }

    if((hi < 4000.0f) || (hi > 5000.0f))
      continue;

    //32 bits LSB first
    for(v = 0, k = 0, b = q; (k < 32) && (b < n); k++)
    {
      e = la_find(b, n, ch, 1);
      q = la_find(e, n, ch, 0);

      if((e >= n) || (q >= n))
        break;

      if(((float)(q - e) * us) > 1100.0f)
        v |= (uint32)1 << k;

      b = q;
    }

    if(k == 32)
    {
      uint32 a = v & 0xFF, na = (v >> 8) & 0xFF, c = (v >> 16) & 0xFF, nc = (v >> 24) & 0xFF;
      uint32 addr = ((a ^ na) == 0xFF) ? a : (a | (na << 8));     //extended NEC: 16 bit address

      la_ev_add(LA_EVT_IR, 0, s, b, addr, c, ((c ^ nc) != 0xFF) ? LA_EVF_CRC : 0);
    }

    i = b;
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

    //v1.01j6
    case LA_PROTO_1WIRE: if(LA_SIG_OK(m[0])) la_dec_ow(m[0]);  break;
    case LA_PROTO_LIN:   if(LA_SIG_OK(m[0])) la_dec_lin(m[0]); break;
    case LA_PROTO_CAN:   if(LA_SIG_OK(m[0])) la_dec_can(m[0]); break;
    case LA_PROTO_DMX:   if(LA_SIG_OK(m[0])) la_dec_dmx(m[0]); break;
    case LA_PROTO_WS:    if(LA_SIG_OK(m[0])) la_dec_ws(m[0]);  break;
    case LA_PROTO_IR:    if(LA_SIG_OK(m[0])) la_dec_ir(m[0]);  break;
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

