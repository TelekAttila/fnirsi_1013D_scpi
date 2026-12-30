//******************************************************************************
/* 
 * File:   generator.c
 * Author: dk
 * 
 * Created on November 26, 2025, 9:52 AM
 */
//******************************************************************************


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
#include "cdc_class.h"
#include "variables.h"

#include "PC_interface.h"

#include "generator.h"
#include "decoder.h"      //v1.01g2: scope_text_keyboard (Raw command)
#include "usb_host.h"     //v1.01g0: external generator on the scope's USB port

//#include <stdint.h>
//#include <stdbool.h>


char numbuffer[NUMBUF_MAX];
uint8 numbuffer_len = 0;
uint8 numchange = 0;


//------------------------------------------------------------
// Vymaže buffer
//------------------------------------------------------------
void buffer_clear(void)
{
    numbuffer_len = 11;
    //numbuf[0] = '\0';
  while (numbuffer_len) {numbuffer[numbuffer_len] = ' ';numbuffer_len--;}
  numbuffer[0] = '_';
  //numbuf[0] = '\0';
}


//------------------------------------------------------------
// Sets the sign.
// '+' or '-'
// If the buffer starts with a number, the sign is inserted at the beginning.
//------------------------------------------------------------
void buffer_set_sign(char sign)
{
  if (sign != '+' && sign != '-') return;

  if (numbuffer_len == 0) 
  {
    // empty buffer -> insert a sign
    numbuffer[0] = sign;
    numbuffer[1] = '\0';
    numbuffer_len = 1;
    return;
  }

  if (numbuffer[0] == '+' || numbuffer[0] == '-') 
  {
    // the sign already exists → we will overwrite it
    numbuffer[0] = sign;
  } 
  else
  {
    // buffer starts with a number → we put a sign in front of it
    if (numbuffer_len < NUMBUF_MAX - 1) 
    {
      // shift right
      for (int i = numbuffer_len; i > 0; i--) { numbuffer[i] = numbuffer[i - 1];}
      numbuffer[0] = sign;
      numbuffer_len++;
      numbuffer[numbuffer_len] = '\0';
    }
  }
}

//------------------------------------------------------------
// Add a digit to the end
//------------------------------------------------------------
void buffer_add_digit(char digit)
{
  if (digit < '0' || digit > '9') return;

  if (numchange == 1){buffer_clear();  numchange = 0;}
    
  if (numbuffer_len < NUMBUF_MAX - 1) 
  {
    numbuffer[numbuffer_len++] = digit;
    numbuffer[numbuffer_len] = '\0';
  }
}

//------------------------------------------------------------
//v1.01g9: a decimal comma (once); buffer_add_digit takes digits only, so the hold-off comma was never written
//------------------------------------------------------------
void buffer_add_comma(void)
{
  uint32 i;

  if (numchange == 1){buffer_clear();  numchange = 0;}

  for (i = 0; i < numbuffer_len; i++)
    if (numbuffer[i] == ',') return;

  //A comma first: "0," (also after a sign)
  if ((numbuffer_len == 0) || ((numbuffer_len == 1) && ((numbuffer[0] == '-') || (numbuffer[0] == '+'))))
    buffer_add_digit('0');

  if (numbuffer_len < NUMBUF_MAX - 1)
  {
    numbuffer[numbuffer_len++] = ',';
    numbuffer[numbuffer_len] = '\0';
  }
}

//------------------------------------------------------------
// Backspace – deletes the last character.
// If it deletes the sign and the numbers remain → buffer without a sign is OK.
//------------------------------------------------------------
void buffer_backspace(void)
{
  if (numbuffer_len == 0) return;

  numbuffer_len--;

  if (numbuffer_len == 0) {
      numbuffer[0] = '\0';
      numbuffer[0] = '_';
    return;
    }

    numbuffer[numbuffer_len] = '\0';
}

//------------------------------------------------------------
// Konverzia buffra na int32
//------------------------------------------------------------
int32 buffer_to_int32(void)
{
    int64 value = 0;
    int sign = 1;  // +1 alebo -1
    uint8 start = 0;

    if (numbuffer_len == 0)
        return 0;

    if (numbuffer[0] == '-') {
        sign = -1;
        start = 1;
    } else if (numbuffer[0] == '+') {
        start = 1;
    }

    for (uint8 i = start; i < numbuffer_len; i++) {
        value = value * 10 + (numbuffer[i] - '0');

        // kontrola pretečenia int32
        if (value > 2147483647LL) {
            if (sign == -1 && value == 2147483648LL)
                return -2147483648;
            return (sign == -1 ? -2147483648 : 2147483647);
        }
    }

    return (int32)(value * sign);
}

//==============================================================================

void buffer_set_number(int32 value)
{
 // clear buffer
  buffer_clear();

  // load the sign
  if (value < 0) { buffer_set_sign('-'); value = -value; } 
    //else { buffer_set_sign('+'); }

  // temporary field for rewriting the number
  char tmp[12];
  int len = 0;

  // special case 0
  if (value == 0) { buffer_add_digit('0'); return; }

  // layout the number from behind
  while (value > 0 && (len < (int)sizeof(tmp))) 
  {
    tmp[len++] = '0' + (value % 10);
    value /= 10;
  }

  // now we rotate the number and put it into the buffer
    for (int i = len - 1; i >= 0; i--) { buffer_add_digit(tmp[i]); }
}


/*
 
 buffer_clear();
if (value < 0)
    value = -value;

 */
//==============================================================================
//v1.01f9: generator source (internal FPGA generator or an external generator described by a profile file on the SD
//card in \generators), rows the source does not support are hidden. The external generator gets its commands as text
//lines; in f9 they go out on the USB serial link (CDC) to the PC, USB Host for a generator on the scope's USB comes later
//(plan in Handoff/HANDOFF_scope.md, 5a). Profile format: generators/_template.txt in the project.
//==============================================================================

#define GEN_MAX_PROFILES      13     //plus "Internal": 14 rows in the list
#define GEN_MAX_WAVES         64
#define GEN_CMD_LEN           48
#define GEN_FILE_LEN          40
#define GEN_NAME_LEN          24
#define GEN_WAVE_NAME_LEN     12
#define GEN_FILE_BUF_SIZE     4096
#define GEN_MAX_BTN           12     //v1.01g3: [buttons] of a profile
#define GEN_MAX_TOG           6      //v1.01g4: [toggles]
#define GEN_MAX_MON           4      //v1.01g4: [monitor]
#define GEN_MAX_GRP           4      //v1.01g5: [group ...] of the side panel
#define GEN_MAX_ITEMS         12     //v1.01g5: toggles, buttons, monitors of all groups
#define GEN_MAX_SPEC          4      //v1.01g5: special memory positions
#define GEN_MAX_MEM           32     //v1.01g6: memory positions with a name / used mark
#define GEN_MEM_NAME          14     //v1.01g6: name length + 1

enum { GIT_TOGGLE = 1, GIT_BUTTON, GIT_MONITOR, GIT_VALUE };   //v1.01g7: GIT_VALUE

typedef struct
{
  uint8  kind;                    //GIT_*
  uint8  group;
  uint8  sw;                      //monitor with an on / off switch
  char   label[16];
  char   a[GEN_CMD_LEN];          //toggle on / button / monitor command
  char   b[GEN_CMD_LEN];          //toggle off / monitor answer form
  char   ton[8];
  char   toff[8];
  char   c[GEN_CMD_LEN];          //v1.01g7: value: form of the read answer (b = read command, a = commands, ton = unit)
  int32  num;                     //v1.01g7: value: the number (set <label>= in the profile)
} GENITEM;

#define GEN_ROW_H             56
#define GEN_MAX_ROWS          7      //power row + 6 setting rows = GEN_MENU_HEIGHT (393)

enum { GC_ON = 0, GC_OFF, GC_WAVE, GC_FREQ, GC_AMPL, GC_OFFSET, GC_DUTY, GC_PHASE, GC_COUNT };

//Rows below the power / source row
enum { GI_WAVE = 0, GI_FREQ, GI_DUTY, GI_AMPL, GI_OFFSET, GI_PHASE, GI_COUNT };

typedef struct
{
  char   file[GEN_FILE_LEN];
  char   name[GEN_NAME_LEN];
  char   usb[8];
  uint32 baud;
  char   format[4];
  char   eol[4];
  uint8  reply;
  uint16 timeout;
  uint16 delay;
  uint8  channels;
  uint32 freq_max;
  uint32 ampl_max;
  uint32 ampl_step;                        //v1.01g9: mV (0 = 1 mV)
  uint32 ampl_min;
  uint32 offs_step;                        //v1.01g9: mV
  int32  offs_min;
  int32  offs_max;
  uint8  offs_limits;                      //v1.01g9: offs_min / offs_max given
  uint8  power;                            //v1.01h1: power= 0 hide the on / off switch, 1 show, 2 (missing) auto
  uint8  nwaves;
  char   wavename[GEN_MAX_WAVES][GEN_WAVE_NAME_LEN];
  uint16 wavecode[GEN_MAX_WAVES];
  char   cmd[2][GC_COUNT][GEN_CMD_LEN];
  char   query[GEN_CMD_LEN];       //v1.01g2: command of the Test button (e.g. "a" = model of a FY2200S)
  char   rcmd[2][GC_COUNT][GEN_CMD_LEN];   //v1.01g3: read back command (read_freq=cf)
  char   rrep[2][GC_COUNT][GEN_CMD_LEN];   //v1.01g3: form of its answer (read_freq_reply=cf{freq_chz})
  uint32 max_len;                          //v1.01g3: longest command with the line end (0 = no limit)
  uint32 nbtn;                             //v1.01g3: [buttons] label=command
  char   btn_label[GEN_MAX_BTN][14];
  char   btn_cmd[GEN_MAX_BTN][GEN_CMD_LEN];
  uint32 mem_count;                        //v1.01g4: [memory] count, save={n} command, load={n} command
  char   mem_save[GEN_CMD_LEN];
  char   mem_load[GEN_CMD_LEN];
  uint32 ntog;                             //v1.01g4: [toggles] label=on|off|text on|text off
  char   tog_label[GEN_MAX_TOG][14];
  char   tog_on[GEN_MAX_TOG][GEN_CMD_LEN];
  char   tog_off[GEN_MAX_TOG][GEN_CMD_LEN];
  char   tog_ton[GEN_MAX_TOG][8];
  char   tog_toff[GEN_MAX_TOG][8];
  uint32 nmon;                             //v1.01g4: [monitor] label=command|form of the answer
  char   mon_label[GEN_MAX_MON][14];
  char   mon_cmd[GEN_MAX_MON][GEN_CMD_LEN];
  char   mon_rep[GEN_MAX_MON][GEN_CMD_LEN];
  uint32 mem_nspec;                        //v1.01g5: special memory positions (special=0:Power ON|1:...)
  uint8  mem_spec_n[GEN_MAX_SPEC];
#if 0 //v1.01h2: longer labels ("Power on parameters")
  char   mem_spec_label[GEN_MAX_SPEC][14];
#endif
  char   mem_spec_label[GEN_MAX_SPEC][24];    //v1.01h2
  uint32 mem_user_from;                    //v1.01g5: first user position
  char   mem_name[GEN_MAX_MEM][GEN_MEM_NAME];   //v1.01g6: name<n>= of [memory]
  char   mem_set[GEN_CMD_LEN];             //v1.01g6: set= command of the Set buttons (e.g. bf{freq_chz:%09d})
  char   mem_set_for[24];                  //v1.01g6: set_for=1,2: positions with a Set button
  char   mem_confirm[24];                  //v1.01g6: confirm=0: Save asks first
  uint32 ngroup;                           //v1.01g5: groups of the side panel
  char   grp_name[GEN_MAX_GRP][14];
  uint32 grp_color[GEN_MAX_GRP];
  uint8  grp_excl[GEN_MAX_GRP];
  char   grp_off[GEN_MAX_GRP][GEN_CMD_LEN];
  uint32 nitem;
  GENITEM item[GEN_MAX_ITEMS];
} GENPROFILE;

typedef struct
{
  uint8  enable;
  uint8  wave;        //index into the profile's wave list
  uint32 freq;        //Hz
  uint32 ampl;        //mV
  int32  offset;      //mV
  uint32 duty;        //%
  uint32 phase;       //degree
  uint32 bad;         //v1.01g3: bit per GC_* item: the value read back from the generator differs
} GENEXTSTATE;

extern uint32 usb_connect;

//v1.01g2: no inlining of the small log and window helpers (-O3 copied them into every caller)
#define GEN_NOINLINE __attribute__((noinline))

static GENPROFILE  gen_prof;

static void gen_log_window(void);   //v1.01g2
static void gen_put_u(char *d, uint32 v);   //v1.01g9
static void gs_text_c(uint32 x, uint32 y, uint32 w, uint32 h, const char *text);   //v1.01h1
static void gs_button(uint32 x, uint32 y, uint32 w, uint32 h, const char *text, uint32 fill, uint32 edge, uint32 textcolor, PFONTDATA font);
static uint32 gs_text_w(const char *text);
static uint32 gen_link_watch(void);   //v1.01g3
static uint8  gen_log_menu = 0;       //v1.01g3: Diagnostics switch for the Log / Comm row
static uint32 gen_mem_slot = 0;       //v1.01g4: memory position of the side panel ({n})
static int32  gen_val_cur = 0;        //v1.01g7: {val} of a panel value item while its commands are formatted
static uint32 gen_mem_used = 0;       //v1.01g6: bit n = position n saved from the scope (settings words 254, 255)
static uint32 gen_mem_have = 0;       //v1.01h2: bit n = the data of position n are in RAM (saved from the scope since the start)
static GENEXTSTATE gen_mem_es[GEN_MAX_MEM][2];   //v1.01h2: menu values of both channels at the Save of a position (RAM only)
extern uint32 settings_confirm_frame; //menu.c
static uint32 gen_profile_set_key(const char *section, const char *key, const char *value);   //v1.01g6
#if 0 //v1.01g5
static uint8  gen_tog_state[GEN_MAX_TOG];   //v1.01g4: toggles of the side panel
#endif
static void   gen_panel_draw_tmp(void);

//v1.01g4: side panel left of the generator menu
#if 0 //v1.01g5: wider and down to the bottom of the trace area
#define GPN_W         150
#define GPN_X         (GEN_MENU_XPOS - GPN_W - 2)
#define GPN_Y         GEN_MENU_YPOS
#define GPN_H         GEN_MENU_HEIGHT
#endif
#if 0 //v1.01g6: two columns
#define GPN_W         200
#endif
#if 0 //v1.01h1: wider (Memory 190 px, groups 220 px)
#define GPN_W         352
#endif
#define GPN_W         420
#define GPN_X         (GEN_MENU_XPOS - GPN_W - 2)
#define GPN_Y         GEN_MENU_YPOS
#define GPN_H         (472 - GEN_MENU_YPOS)
#define GPN_STAT_H    22                                  //v1.01g7: status line over the whole panel
#define GPN_STAT_Y    (GPN_Y + GPN_H - GPN_STAT_H - 4)    //its lowest place (v1.01g8: right under the columns)
static uint32 gen_panel_touch(void);
static void   gen_panel_tick(void);
static void   gen_panel_close(void);    //v1.01g5
static void   gen_panel_values_read(void);   //v1.01g7
static uint32 gpn_stat_y;                    //v1.01g8
static void gen_read_all(uint32 update);
static uint8       gen_ext = 0;                 //0 internal, 1 external profile loaded
static uint8       gen_ch  = 0;                 //external channel 0 / 1
static GENEXTSTATE gen_es[2];
static char        gen_saved_file[13];          //the profile name from the settings (first 12 characters)
static uint8       gen_saved_pending = 0;       //1 = load that profile when first needed
static char        gen_file_buf[GEN_FILE_BUF_SIZE + 1];

static uint8       gen_items[GI_COUNT];         //visible rows
static uint8       gen_nitems = 0;

static char        gen_list_file[GEN_MAX_PROFILES][GEN_FILE_LEN];
static char        gen_list_name[GEN_MAX_PROFILES + 2][GEN_NAME_LEN];
#define GEN_DESC_LEN       32
static char        gen_list_desc[GEN_MAX_PROFILES + 2][GEN_DESC_LEN];   //v1.01g9: second line in the list   //v1.01g2: + the "Log / Comm" row
static uint32      gen_list_count = 0;

//------------------------------------------------------------------------------
//Small string helpers (libc strlen is not linked)

static uint32 gs_len(const char *s)
{
  uint32 n = 0;

  while(s[n])
    n++;

  return(n);
}

static void gs_copy(char *d, const char *s, uint32 size)
{
  uint32 n = 0;

  while(s[n] && (n < (size - 1)))
  {
    d[n] = s[n];
    n++;
  }

  d[n] = 0;
}

static char gs_lower(char c)
{
  return(((c >= 'A') && (c <= 'Z')) ? (c + ('a' - 'A')) : c);
}

static uint32 gs_eq_nocase(const char *a, const char *b)
{
  while(*a && *b)
  {
    if(gs_lower(*a) != gs_lower(*b))
      return(0);

    a++;
    b++;
  }

  return(*a == *b);
}

static uint32 gs_prefix_nocase(const char *s, const char *prefix, uint32 n)
{
  uint32 i;

  for(i = 0; (i < n) && prefix[i]; i++)
  {
    if(gs_lower(s[i]) != gs_lower(prefix[i]))
      return(0);
  }

  return(1);
}

static uint32 gs_atou(const char *s)
{
  uint32 v = 0;

  while((*s == ' ') || (*s == '\t'))
    s++;

  while((*s >= '0') && (*s <= '9'))
    v = (v * 10) + (*s++ - '0');

  return(v);
}

//------------------------------------------------------------------------------
//Defaults of the external channels

static void gen_ext_defaults(void)
{
  uint32 c;

  for(c = 0; c < 2; c++)
  {
    gen_es[c].enable = 0;
    gen_es[c].wave   = 0;
    gen_es[c].freq   = 1000;
    gen_es[c].ampl   = 1000;
    gen_es[c].offset = 0;
    gen_es[c].duty   = 50;
    gen_es[c].phase  = 0;
  }
}

//------------------------------------------------------------------------------
//Profile file: key=value lines, [ch1] / [ch2] sections, # or ; at the start and " ;" after a value are comments

static void gen_unescape(char *d, const char *s, uint32 size)
{
  uint32 n = 0;

  while(*s && (n < (size - 1)))
  {
    if((*s == '\\') && s[1])
    {
      s++;

      if(*s == 'n')      d[n++] = '\n';
      else if(*s == 'r') d[n++] = '\r';
      else if(*s == 't') d[n++] = '\t';
      else               d[n++] = *s;
    }
    else
    {
      d[n++] = *s;
    }

    s++;
  }

  d[n] = 0;
}

static void gen_parse_waves(const char *v)
{
  gen_prof.nwaves = 0;

  while(*v && (gen_prof.nwaves < GEN_MAX_WAVES))
  {
    char  *name = gen_prof.wavename[gen_prof.nwaves];
    uint32 n = 0;

    while((*v == ' ') || (*v == ','))
      v++;

    if(!*v)
      break;

    while(*v && (*v != ':') && (*v != ','))
    {
      if(n < (GEN_WAVE_NAME_LEN - 1))
        name[n++] = *v;

      v++;
    }

    //No trailing blanks in the name
    while(n && (name[n - 1] == ' '))
      n--;

    name[n] = 0;

    if(*v == ':')
    {
      v++;
      gen_prof.wavecode[gen_prof.nwaves] = (uint16)gs_atou(v);

      while(*v && (*v != ','))
        v++;
    }
    else
    {
      //Without a code the position in the list
      gen_prof.wavecode[gen_prof.nwaves] = gen_prof.nwaves;
    }

    if(n)
      gen_prof.nwaves++;
  }
}

//v1.01g5: colour names of the groups
static uint32 gen_color(const char *v)
{
  if(gs_eq_nocase(v, "green"))   return(0x0030C030);
  if(gs_eq_nocase(v, "orange"))  return(0x00FF8C00);
  if(gs_eq_nocase(v, "blue"))    return(0x003C8CFF);
  if(gs_eq_nocase(v, "red"))     return(0x00E03030);
  if(gs_eq_nocase(v, "yellow"))  return(0x00E0D000);
  if(gs_eq_nocase(v, "cyan"))    return(0x0000C8C8);
  if(gs_eq_nocase(v, "magenta")) return(0x00D040D0);

  return(0x00909090);
}

//v1.01g5: a group (name, colour); -1 when full
static int32 gen_group_new(const char *name, uint32 color)
{
  uint32 g;

  if(gen_prof.ngroup >= GEN_MAX_GRP)
    return(-1);

  g = gen_prof.ngroup++;
  gs_copy(gen_prof.grp_name[g], name, sizeof(gen_prof.grp_name[0]));
  gen_prof.grp_color[g] = color;
  gen_prof.grp_excl[g] = 0;
  gen_prof.grp_off[g][0] = 0;

  return(g);
}

//v1.01g5: the grey group of the old [toggles] / [buttons] / [monitor] sections
static int32 gen_group_default(void)
{
  uint32 g;

  for(g = 0; g < gen_prof.ngroup; g++)
    if(gs_eq_nocase(gen_prof.grp_name[g], "Functions"))
      return(g);

  return(gen_group_new("Functions", 0x00909090));
}

//v1.01g5: an item: kind, group, label, value "a|b|c|d"
static void gen_item_add(uint32 kind, int32 group, const char *label, char *val)
{
  char   *part[4] = { val, "", "", "" };
  uint32  np = 1;
  char   *p;
  GENITEM *it;

  if((group < 0) || (gen_prof.nitem >= GEN_MAX_ITEMS))
    return;

  for(p = val; *p && (np < 4); p++)
  {
    if(*p == '|')
    {
      *p = 0;
      part[np++] = p + 1;
    }
  }

  it = &gen_prof.item[gen_prof.nitem++];
  it->kind  = kind;
  it->group = group;
  it->sw    = 0;
  gs_copy(it->label, label, sizeof(it->label));
  gs_copy(it->a, part[0], GEN_CMD_LEN);
  gs_copy(it->b, part[1], GEN_CMD_LEN);

  if(kind == GIT_TOGGLE)
  {
    gs_copy(it->ton, part[2][0] ? part[2] : "On", sizeof(it->ton));
    gs_copy(it->toff, part[3][0] ? part[3] : "Off", sizeof(it->toff));
  }
  else if(kind == GIT_MONITOR)
  {
    it->sw = gs_eq_nocase(part[2], "switch");
  }
  else if(kind == GIT_VALUE)
  {
    //v1.01g7: value Label=unit|commands;...|read command|form of the answer
    gs_copy(it->ton, part[0], sizeof(it->ton));
    gs_copy(it->a, part[1], GEN_CMD_LEN);
    gs_copy(it->b, part[2], GEN_CMD_LEN);
    gs_copy(it->c, part[3], GEN_CMD_LEN);
    it->num = 0;
  }
}

static void gen_parse_line(char *line, int32 *section)
{
  char  *key, *val, *p;
  uint32 c;
  static const char *cmdkeys[GC_COUNT] = { "on", "off", "wave", "freq", "ampl", "offset", "duty", "phase" };

  //Leading blanks
  while((*line == ' ') || (*line == '\t'))
    line++;

  //Comment and empty lines
  if((*line == 0) || (*line == '#') || (*line == ';'))
    return;

  //A comment after the value: blank followed by ';'
  for(p = line; *p; p++)
  {
    if(((*p == ' ') || (*p == '\t')) && (p[1] == ';'))
    {
      *p = 0;
      break;
    }
  }

  //Trailing blanks
  p = line + gs_len(line);

  while((p > line) && ((p[-1] == ' ') || (p[-1] == '\t') || (p[-1] == '\r')))
    *--p = 0;

  //Section
  if(*line == '[')
  {
    if(gs_eq_nocase(line, "[ch1]"))
      *section = 0;
    else if(gs_eq_nocase(line, "[ch2]"))
      *section = 1;
    else if(gs_eq_nocase(line, "[buttons]"))
      *section = -3;     //v1.01g3
    else if(gs_eq_nocase(line, "[memory]"))
      *section = -4;     //v1.01g4
    else if(gs_eq_nocase(line, "[toggles]"))
      *section = -5;
    else if(gs_eq_nocase(line, "[monitor]"))
      *section = -6;
    else if(gs_prefix_nocase(line, "[group ", 7))
    {
      //v1.01g5: [group Name]
      char   n[14];
      uint32 k = 0;
      int32  g;

      for(p = line + 7; *p && (*p != ']') && (k < (sizeof(n) - 1)); p++)
        n[k++] = *p;

      n[k] = 0;
      g = gen_group_new(n, 0x00909090);
      *section = (g < 0) ? -2 : (-100 - g);
    }
    else
      *section = -2;

    return;
  }

  //key=value
  for(p = line; *p && (*p != '='); p++)
    ;

  if(*p != '=')
    return;

  *p = 0;
  key = line;
  val = p + 1;

  //No blanks around the key and at the start of the value
  p = key + gs_len(key);

  while((p > key) && ((p[-1] == ' ') || (p[-1] == '\t')))
    *--p = 0;

  while((*val == ' ') || (*val == '\t'))
    val++;

  //v1.01g3: [buttons]: label=command
  if(*section == -3)
  {
    //v1.01g5: also into the grey group of the new side panel
    {
      char v2[GEN_CMD_LEN];

      gs_copy(v2, val, sizeof(v2));
      gen_item_add(GIT_BUTTON, gen_group_default(), key, v2);
    }

    if(gen_prof.nbtn < GEN_MAX_BTN)
    {
      gs_copy(gen_prof.btn_label[gen_prof.nbtn], key, sizeof(gen_prof.btn_label[0]));
      gs_copy(gen_prof.btn_cmd[gen_prof.nbtn], val, GEN_CMD_LEN);
      gen_prof.nbtn++;
    }

    return;
  }

  //v1.01g5: [group Name]: color=, exclusive=, monitor_off=, toggle <label>=, button <label>=, monitor <label>=
  if(*section <= -100)
  {
    int32 g = -100 - *section;

    if(gs_eq_nocase(key, "color"))             gen_prof.grp_color[g] = gen_color(val);
    else if(gs_eq_nocase(key, "exclusive"))    gen_prof.grp_excl[g] = (gs_atou(val) != 0);
    else if(gs_eq_nocase(key, "monitor_off"))  gs_copy(gen_prof.grp_off[g], val, GEN_CMD_LEN);
    else if(gs_prefix_nocase(key, "toggle ", 7))  gen_item_add(GIT_TOGGLE, g, key + 7, val);
    else if(gs_prefix_nocase(key, "button ", 7))  gen_item_add(GIT_BUTTON, g, key + 7, val);
    else if(gs_prefix_nocase(key, "monitor ", 8)) gen_item_add(GIT_MONITOR, g, key + 8, val);
    else if(gs_prefix_nocase(key, "value ", 6))   gen_item_add(GIT_VALUE, g, key + 6, val);     //v1.01g7
    else if(gs_prefix_nocase(key, "set ", 4))
    {
      //v1.01g7: set <label>=number: the last value of a value item (written by the panel)
      uint32 i;

      for(i = 0; i < gen_prof.nitem; i++)
      {
        if((gen_prof.item[i].group == g) && (gen_prof.item[i].kind == GIT_VALUE) && gs_eq_nocase(gen_prof.item[i].label, key + 4))
          gen_prof.item[i].num = (*val == '-') ? -(int32)gs_atou(val + 1) : (int32)gs_atou(val);
      }
    }

    return;
  }

  //v1.01g4: [memory] count=, save=, load=
  if(*section == -4)
  {
    if(gs_eq_nocase(key, "count"))     gen_prof.mem_count = gs_atou(val);
    else if(gs_eq_nocase(key, "user_from")) gen_prof.mem_user_from = gs_atou(val);   //v1.01g5
    else if(gs_eq_nocase(key, "set"))       gs_copy(gen_prof.mem_set, val, GEN_CMD_LEN);                 //v1.01g6
    else if(gs_eq_nocase(key, "set_for"))   gs_copy(gen_prof.mem_set_for, val, sizeof(gen_prof.mem_set_for));
    else if(gs_eq_nocase(key, "confirm"))   gs_copy(gen_prof.mem_confirm, val, sizeof(gen_prof.mem_confirm));
    else if(gs_prefix_nocase(key, "name", 4) && (key[4] >= '0') && (key[4] <= '9'))
    {
      uint32 n = gs_atou(&key[4]);

      if(n < GEN_MAX_MEM)
        gs_copy(gen_prof.mem_name[n], val, GEN_MEM_NAME);
    }
    else if(gs_eq_nocase(key, "special"))
    {
      //v1.01g5: special=0:Power ON|1:Sweep begin|2:Sweep end
      char *q = val;

      gen_prof.mem_nspec = 0;

      while(*q && (gen_prof.mem_nspec < GEN_MAX_SPEC))
      {
        uint32 n = gen_prof.mem_nspec, k = 0;

        gen_prof.mem_spec_n[n] = (uint8)gs_atou(q);

        while(*q && (*q != ':') && (*q != '|'))
          q++;

        if(*q == ':')
          q++;

        while(*q && (*q != '|') && (k < (sizeof(gen_prof.mem_spec_label[0]) - 1)))
          gen_prof.mem_spec_label[n][k++] = *q++;

        gen_prof.mem_spec_label[n][k] = 0;
        gen_prof.mem_nspec++;

        if(*q == '|')
          q++;
      }
    }
    else if(gs_eq_nocase(key, "save")) gs_copy(gen_prof.mem_save, val, GEN_CMD_LEN);
    else if(gs_eq_nocase(key, "load")) gs_copy(gen_prof.mem_load, val, GEN_CMD_LEN);

    return;
  }

  //v1.01g4: [toggles] label=on command|off command|text on|text off, [monitor] label=command|form of the answer
  if((*section == -5) || (*section == -6))
  {
    char  *part[4] = { val, "", "", "" };
    uint32 np = 1;

    for(p = val; *p && (np < 4); p++)
    {
      if(*p == '|')
      {
        *p = 0;
        part[np++] = p + 1;
      }
    }

    //v1.01g5: also into the grey group "Functions" of the new side panel (the parts were cut at '|' already: join)
    {
      char   v2[GEN_CMD_LEN * 2];
      uint32 j;

      v2[0] = 0;

      for(j = 0; j < np; j++)
      {
        if(j)
          gs_copy(v2 + gs_len(v2), "|", sizeof(v2) - gs_len(v2));

        gs_copy(v2 + gs_len(v2), part[j], sizeof(v2) - gs_len(v2));
      }

      gen_item_add((*section == -5) ? GIT_TOGGLE : GIT_MONITOR, gen_group_default(), key, v2);
    }

    if((*section == -5) && (gen_prof.ntog < GEN_MAX_TOG))
    {
      c = gen_prof.ntog++;
      gs_copy(gen_prof.tog_label[c], key, sizeof(gen_prof.tog_label[0]));
      gs_copy(gen_prof.tog_on[c], part[0], GEN_CMD_LEN);
      gs_copy(gen_prof.tog_off[c], part[1], GEN_CMD_LEN);
      gs_copy(gen_prof.tog_ton[c], part[2][0] ? part[2] : "On", sizeof(gen_prof.tog_ton[0]));
      gs_copy(gen_prof.tog_toff[c], part[3][0] ? part[3] : "Off", sizeof(gen_prof.tog_toff[0]));
    }
    else if((*section == -6) && (gen_prof.nmon < GEN_MAX_MON))
    {
      c = gen_prof.nmon++;
      gs_copy(gen_prof.mon_label[c], key, sizeof(gen_prof.mon_label[0]));
      gs_copy(gen_prof.mon_cmd[c], part[0], GEN_CMD_LEN);
      gs_copy(gen_prof.mon_rep[c], part[1], GEN_CMD_LEN);
    }

    return;
  }

  //Channel commands
  if(*section >= 0)
  {
    for(c = 0; c < GC_COUNT; c++)
    {
      if(gs_eq_nocase(key, cmdkeys[c]))
      {
        gs_copy(gen_prof.cmd[*section][c], val, GEN_CMD_LEN);
        return;
      }
    }

    //v1.01g3: read_<item>=command, read_<item>_reply=form of the answer
    if(gs_prefix_nocase(key, "read_", 5))
    {
      for(c = 0; c < GC_COUNT; c++)
      {
        uint32 k = gs_len(cmdkeys[c]);

        if(gs_prefix_nocase(&key[5], cmdkeys[c], k))
        {
          if(key[5 + k] == 0)
            gs_copy(gen_prof.rcmd[*section][c], val, GEN_CMD_LEN);
          else if(gs_eq_nocase(&key[5 + k], "_reply"))
            gs_copy(gen_prof.rrep[*section][c], val, GEN_CMD_LEN);
          else
            continue;

          return;
        }
      }
    }

    return;
  }

  if(*section != -1)
    return;

  //Global keys
  if(gs_eq_nocase(key, "name"))          gs_copy(gen_prof.name, val, GEN_NAME_LEN);
  else if(gs_eq_nocase(key, "usb"))      gs_copy(gen_prof.usb, val, sizeof(gen_prof.usb));
  else if(gs_eq_nocase(key, "baud"))     gen_prof.baud = gs_atou(val);
  else if(gs_eq_nocase(key, "format"))   gs_copy(gen_prof.format, val, sizeof(gen_prof.format));
  else if(gs_eq_nocase(key, "eol"))      gen_unescape(gen_prof.eol, val, sizeof(gen_prof.eol));
  else if(gs_eq_nocase(key, "reply"))    gen_prof.reply = gs_eq_nocase(val, "line") ? 1 : 0;
  else if(gs_eq_nocase(key, "timeout"))  gen_prof.timeout = (uint16)gs_atou(val);
  else if(gs_eq_nocase(key, "delay"))    gen_prof.delay = (uint16)gs_atou(val);
  else if(gs_eq_nocase(key, "channels")) gen_prof.channels = (gs_atou(val) >= 2) ? 2 : 1;
  else if(gs_eq_nocase(key, "waves"))    gen_parse_waves(val);
  else if(gs_eq_nocase(key, "freq_max")) gen_prof.freq_max = gs_atou(val);
  else if(gs_eq_nocase(key, "ampl_max")) gen_prof.ampl_max = gs_atou(val);
  else if(gs_eq_nocase(key, "ampl_step")) gen_prof.ampl_step = gs_atou(val);      //v1.01g9
  else if(gs_eq_nocase(key, "power"))     gen_prof.power = (gs_eq_nocase(val, "0") || gs_eq_nocase(val, "no") || gs_eq_nocase(val, "off")) ? 0 : 1;   //v1.01h1
  else if(gs_eq_nocase(key, "ampl_min"))  gen_prof.ampl_min = gs_atou(val);
  else if(gs_eq_nocase(key, "offs_step")) gen_prof.offs_step = gs_atou(val);
  else if(gs_eq_nocase(key, "offs_min"))  { gen_prof.offs_min = (*val == '-') ? -(int32)gs_atou(val + 1) : (int32)gs_atou(val); gen_prof.offs_limits = 1; }
  else if(gs_eq_nocase(key, "offs_max"))  { gen_prof.offs_max = (*val == '-') ? -(int32)gs_atou(val + 1) : (int32)gs_atou(val); gen_prof.offs_limits = 1; }
  else if(gs_eq_nocase(key, "query"))    gs_copy(gen_prof.query, val, GEN_CMD_LEN);   //v1.01g2
  else if(gs_eq_nocase(key, "max_len"))  gen_prof.max_len = gs_atou(val);                 //v1.01g3
}

//Load \generators\<file>. 1 when loaded.
static uint32 gen_profile_load(const char *file)
{
  FIL    fp;
  UINT   got = 0;
  char   path[GEN_FILE_LEN + 16];
  char  *line, *p;
  int32  section = -1;
  uint32 c, k;

  gs_copy(path, "\\generators\\", sizeof(path));
  k = gs_len(path);
  gs_copy(&path[k], file, sizeof(path) - k);

  if(f_open(&fp, path, FA_READ) != FR_OK)
    return(0);

  if(f_read(&fp, gen_file_buf, GEN_FILE_BUF_SIZE, &got) != FR_OK)
    got = 0;

  f_close(&fp);

  if(got == 0)
    return(0);

  gen_file_buf[got] = 0;

  //Defaults
  for(p = (char *)&gen_prof, k = 0; k < sizeof(gen_prof); k++)
    p[k] = 0;

  gs_copy(gen_prof.file, file, GEN_FILE_LEN);
  gs_copy(gen_prof.name, file, GEN_NAME_LEN);
  gs_copy(gen_prof.usb, "auto", sizeof(gen_prof.usb));
  gs_copy(gen_prof.format, "8N1", sizeof(gen_prof.format));
  gen_prof.eol[0]   = '\n';
  gen_prof.baud     = 115200;
  gen_prof.timeout  = 300;
  gen_prof.delay    = 30;
  gen_prof.channels = 1;
  gen_prof.power    = 2;     //v1.01h1: auto

  //Line by line
  line = gen_file_buf;

  for(p = gen_file_buf; ; p++)
  {
    if((*p == '\n') || (*p == 0))
    {
      c = *p;
      *p = 0;
      gen_parse_line(line, &section);

      if(c == 0)
        break;

      line = p + 1;
    }
  }

  return(1);
}

//------------------------------------------------------------------------------
//The profiles in \generators (*.txt, the name from the "name=" line)

static void gen_scan_profiles(void)
{
  DIR     dir;
  FILINFO fno;
  uint32  n;
  char    cur[GEN_FILE_LEN];

  //The scan loads every profile into gen_prof: remember the one in use
  gs_copy(cur, gen_ext ? gen_prof.file : "", sizeof(cur));

  gen_list_count = 0;
  gs_copy(gen_list_name[0], "Internal", GEN_NAME_LEN);

  if(f_opendir(&dir, "\\generators") != FR_OK)
    return;

  while((gen_list_count < GEN_MAX_PROFILES) && (f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    n = gs_len(fno.fname);

    //Only .txt files, not the template (name starting with '_') and no folders
    if((fno.fattrib & AM_DIR) || (n < 5) || (n >= GEN_FILE_LEN) || (fno.fname[0] == '_') || !gs_eq_nocase(&fno.fname[n - 4], ".txt"))
      continue;

    gs_copy(gen_list_file[gen_list_count], fno.fname, GEN_FILE_LEN);
    gs_copy(gen_list_name[gen_list_count + 1], fno.fname, GEN_NAME_LEN);

    //The shown name from the file
    if(gen_profile_load(fno.fname))
    {
      char *d = gen_list_desc[gen_list_count + 1];

      gs_copy(gen_list_name[gen_list_count + 1], gen_prof.name, GEN_NAME_LEN);

      //v1.01g9: a short description: "9600 8N1  usb auto  2 ch"
      gen_put_u(d, gen_prof.baud);
      gs_copy(d + gs_len(d), " ", GEN_DESC_LEN - gs_len(d));
      gs_copy(d + gs_len(d), gen_prof.format, GEN_DESC_LEN - gs_len(d));
      gs_copy(d + gs_len(d), "  usb ", GEN_DESC_LEN - gs_len(d));
      gs_copy(d + gs_len(d), gen_prof.usb, GEN_DESC_LEN - gs_len(d));
      gs_copy(d + gs_len(d), (gen_prof.channels == 2) ? "  2 ch" : "  1 ch", GEN_DESC_LEN - gs_len(d));
    }
    else
    {
      gs_copy(gen_list_desc[gen_list_count + 1], "profile not readable", GEN_DESC_LEN);
    }

    gen_list_count++;
  }

  f_closedir(&dir);

  //The scan used gen_prof: load the chosen one again
  if(gen_ext && !gen_profile_load(cur))
    gen_ext = 0;
}

//------------------------------------------------------------------------------
//Visible rows of the source in use

static void gen_build_items(void)
{
  uint32 c = gen_ch;

  gen_nitems = 0;

  if(!gen_ext)
  {
    //Internal FPGA generator: a square wave with frequency and duty (both FPGA types, 0x51 / 0x52 or 0x6C / 0x6D);
    //the wave form, amplitude, offset and phase are not set by the FPGA, so these rows are hidden
    gen_items[gen_nitems++] = GI_FREQ;
    gen_items[gen_nitems++] = GI_DUTY;
    return;
  }

  if(gen_prof.cmd[c][GC_WAVE][0] && gen_prof.nwaves)  gen_items[gen_nitems++] = GI_WAVE;
  if(gen_prof.cmd[c][GC_FREQ][0])                     gen_items[gen_nitems++] = GI_FREQ;
  if(gen_prof.cmd[c][GC_DUTY][0])                     gen_items[gen_nitems++] = GI_DUTY;
  if(gen_prof.cmd[c][GC_AMPL][0])                     gen_items[gen_nitems++] = GI_AMPL;
  if(gen_prof.cmd[c][GC_OFFSET][0])                   gen_items[gen_nitems++] = GI_OFFSET;
  if(gen_prof.cmd[c][GC_PHASE][0])                    gen_items[gen_nitems++] = GI_PHASE;
}

//Load the profile from the settings when first needed (SD card is mounted by then)
static void gen_ensure_loaded(void)
{
  if(!gen_saved_pending)
    return;

  if(gen_saved_file[0])
  {
    DIR     dir;
    FILINFO fno;

    FRESULT res;

    //Find the file by the saved first 12 characters (card not ready: try again next time; the name stays saved also
    //when the file is not there)
    res = f_opendir(&dir, "\\generators");

    if((res != FR_NOT_READY) && (res != FR_NOT_ENABLED) && (res != FR_DISK_ERR))
      gen_saved_pending = 0;

    if(res == FR_OK)
    {

      while((f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
      {
        if(gs_prefix_nocase(fno.fname, gen_saved_file, 12) && (gs_len(fno.fname) >= gs_len(gen_saved_file)))
        {
          if(gen_profile_load(fno.fname))
            gen_ext = 1;

          break;
        }
      }

      f_closedir(&dir);
    }
  }
  else
  {
    gen_saved_pending = 0;
  }

  if(gen_ext && (gen_ch >= gen_prof.channels))
    gen_ch = 0;
}

//------------------------------------------------------------------------------
//Command text: the template with {key} or {key:format}. Keys: freq_hz, freq_mhz (millihertz), freq_uhz, freq_chz (centihertz), ampl_v, ampl_mv,
//offs_v, offs_mv, duty, phase, wave. Formats: %u %d, %0Nu (N digits with leading zeros), %Nu, %.Nf (N decimals).

static char *gen_put_dec(char *d, char *end, uint64 v, uint32 width, uint32 zero)
{
  char   tmp[24];
  uint32 n = 0;

  do
  {
    tmp[n++] = '0' + (v % 10);
    v /= 10;
  } while(v && (n < sizeof(tmp)));

  while((n < width) && (n < sizeof(tmp)))
    tmp[n++] = zero ? '0' : ' ';

  while(n && (d < end))
    *d++ = tmp[--n];

  return(d);
}

static void gen_format(char *out, uint32 size, const char *tpl)
{
  GENEXTSTATE *es  = &gen_es[gen_ch];
  char        *d   = out;
  char        *end = out + size - 1;

  while(*tpl && (d < end))
  {
    char   key[16];
    char   fmt[12];
    uint32 k = 0, f = 0;
    int64  value = 0;
    uint32 scale = 0;     //decimals already in the value (mV -> V: 3)
    uint32 neg;
    uint64 mag;
    uint32 width = 0, zero = 0, prec = 0, hasprec = 0;
    char   conv;

    if(*tpl != '{')
    {
      *d++ = *tpl++;
      continue;
    }

    tpl++;

    while(*tpl && (*tpl != '}') && (*tpl != ':') && (k < (sizeof(key) - 1)))
      key[k++] = *tpl++;

    key[k] = 0;

    if(*tpl == ':')
    {
      tpl++;

      while(*tpl && (*tpl != '}') && (f < (sizeof(fmt) - 1)))
        fmt[f++] = *tpl++;
    }

    fmt[f] = 0;

    while(*tpl && (*tpl != '}'))
      tpl++;

    if(*tpl == '}')
      tpl++;

    //The value
    if(gs_eq_nocase(key, "freq_hz"))        value = es->freq;
    else if(gs_eq_nocase(key, "freq_mhz"))  value = (int64)es->freq * 1000;
    else if(gs_eq_nocase(key, "freq_uhz"))  value = (int64)es->freq * 1000000;
    else if(gs_eq_nocase(key, "freq_chz"))  value = (int64)es->freq * 100;      //v1.01g0: centihertz (FY2200S)
    else if(gs_eq_nocase(key, "ampl_v"))    { value = es->ampl;   scale = 3; }
    else if(gs_eq_nocase(key, "ampl_mv"))   value = es->ampl;
    else if(gs_eq_nocase(key, "offs_v"))    { value = es->offset; scale = 3; }
    else if(gs_eq_nocase(key, "offs_mv"))   value = es->offset;
    else if(gs_eq_nocase(key, "duty"))      value = es->duty;
    else if(gs_eq_nocase(key, "phase"))     value = es->phase;
    else if(gs_eq_nocase(key, "wave"))      value = (es->wave < gen_prof.nwaves) ? gen_prof.wavecode[es->wave] : 0;
    else if(gs_eq_nocase(key, "n"))         value = gen_mem_slot;      //v1.01g4: memory position
    else if(gs_eq_nocase(key, "val"))       value = gen_val_cur;                     //v1.01g7: value of a panel item
    else if(gs_eq_nocase(key, "val_hz"))    value = gen_val_cur;
    else if(gs_eq_nocase(key, "val_chz"))   value = (int64)gen_val_cur * 100;
    else if(gs_eq_nocase(key, "val_mhz"))   value = (int64)gen_val_cur * 1000;
    else if(gs_eq_nocase(key, "val_uhz"))   value = (int64)gen_val_cur * 1000000;

    //The format, default: whole numbers as they are, values in V with 3 decimals
    conv = scale ? 'f' : 'd';

    if(scale)
    {
      prec = scale;
      hasprec = 1;
    }

    if(fmt[0] == '%')
    {
      char *q = &fmt[1];

      if(*q == '0')
      {
        zero = 1;
        q++;
      }

      while((*q >= '0') && (*q <= '9'))
        width = (width * 10) + (*q++ - '0');

      if(*q == '.')
      {
        q++;
        prec = 0;
        hasprec = 1;

        while((*q >= '0') && (*q <= '9'))
          prec = (prec * 10) + (*q++ - '0');
      }

      if(*q)
        conv = *q;
    }

#if 0 //v1.01g0: the width counted only the whole part (printf counts the whole text: %04.1f -> 05.0)
    neg = (value < 0);
    mag = neg ? (uint64)(-value) : (uint64)value;

    if(neg && (d < end))
      *d++ = '-';

    if((conv == 'f') && hasprec)
    {
      uint64 div = 1, frac;
      uint32 i;

      for(i = 0; i < scale; i++)
        div *= 10;

      d = gen_put_dec(d, end, mag / div, width, zero);

      if(prec && (d < end))
      {
        *d++ = '.';
        frac = mag % div;

        //Digits of the fraction: the value's own decimals, then zeros
        for(i = 0; i < prec; i++)
        {
          uint32 digit = 0;

          if(i < scale)
          {
            uint64 p10 = 1;
            uint32 j;

            for(j = i + 1; j < scale; j++)
              p10 *= 10;

            digit = (uint32)((frac / p10) % 10);
          }

          if(d < end)
            *d++ = '0' + digit;
        }
      }
    }
    else
    {
      //Whole number (values in V are cut to whole volts)
      uint64 div = 1;
      uint32 i;

      for(i = 0; i < scale; i++)
        div *= 10;

      d = gen_put_dec(d, end, mag / div, width, zero);
    }
#endif
    //v1.01g0: the number as text first (sign, whole part, decimals), then padded to the width like printf
    {
      char   num[40];
      char  *q = num;
      char  *qe = num + sizeof(num) - 1;
      uint64 div = 1;
      uint32 i, len;

      neg = (value < 0);
      mag = neg ? (uint64)(-value) : (uint64)value;

      for(i = 0; i < scale; i++)
        div *= 10;

      //Fewer decimals than the value has: rounded (-250 mV with %.1f -> -0.3)
      if((conv == 'f') && hasprec && (prec < scale))
      {
        uint64 half = 5;

        for(i = prec + 1; i < scale; i++)
          half *= 10;

        mag += half;
      }

      if(neg)
        *q++ = '-';

      q = gen_put_dec(q, qe, mag / div, 0, 0);

      if((conv == 'f') && hasprec && prec)
      {
        uint64 frac = mag % div;

        if(q < qe)
          *q++ = '.';

        //Digits of the fraction: the value's own decimals, then zeros
        for(i = 0; i < prec; i++)
        {
          uint32 digit = 0;

          if(i < scale)
          {
            uint64 p10 = 1;
            uint32 j;

            for(j = i + 1; j < scale; j++)
              p10 *= 10;

            digit = (uint32)((frac / p10) % 10);
          }

          if(q < qe)
            *q++ = '0' + digit;
        }
      }

      *q = 0;
      len = q - num;

      //Sign first, zeros after it; or blanks before all
      q = num;

      if(zero && neg && (d < end))
      {
        *d++ = '-';
        q++;
      }

      for(i = len; (i < width) && (d < end); i++)
        *d++ = zero ? '0' : ' ';

      while(*q && (d < end))
        *d++ = *q++;
    }
  }

  *d = 0;
}

//------------------------------------------------------------------------------
//Sending. f9: the USB serial link to the PC (CDC). Returns 1 when sent.

//v1.01g0: profile "usb=pc" keeps the f9 way (commands to the PC on the USB serial link), every other value (ch340, cdc,
//auto) puts the scope's USB in host mode for a generator plugged into the scope
static uint32 gen_uses_host(void)
{
  return(gen_ext && !gs_eq_nocase(gen_prof.usb, "pc"));
}

//Host on for a host profile, off (device mode as set) otherwise
static void gen_host_sync(void)
{
  //v1.01g2: the profile whose chip / line settings the host has
  static char host_file[GEN_FILE_LEN] = "";

  if(gen_uses_host())
  {
    if(!usb_host_active())
    {
      usb_host_set_chip(gen_prof.usb);
      usb_host_start(gen_prof.baud, gen_prof.format);
      gs_copy(host_file, gen_prof.file, sizeof(host_file));
    }
    else if(!gs_eq_nocase(host_file, gen_prof.file))
    {
      //Another generator profile while the host runs: its chip and line settings
      usb_host_set_chip(gen_prof.usb);
      usb_host_set_line(gen_prof.baud, gen_prof.format);
      gs_copy(host_file, gen_prof.file, sizeof(host_file));
    }

    usb_host_poll();
  }
  else if(usb_host_active())
  {
    usb_host_stop();
  }
}

//Link state: 0 none, 1 ready, 2 a device that failed (host only)
static uint32 gen_link_state(void)
{
  if(gen_uses_host())
  {
    if(usb_host_state() == UH_STATE_READY)
      return(1);

    return((usb_host_state() == UH_STATE_ERROR) ? 2 : 0);
  }

  return(((USB_CH340 == 1) && usb_connect) ? 1 : 0);
}

static uint32 gen_link_ok(void)
{
  return(gen_link_state() == 1);
}

//Host: what the generator sent is read and dropped; with reply=line wait (max timeout) for the end of its answer
static void gen_host_reply(uint32 wait)
{
  uint8  b[64];
  int32  n;
  uint32 i, start = timer0_get_ticks();

  while(1)
  {
    n = usb_host_read(b, sizeof(b));

    for(i = 0; i < (uint32)((n > 0) ? n : 0); i++)
    {
      if(b[i] == '\n')
        wait = 0;
    }

    if(!wait && (n <= 0))
      break;

    if((timer0_get_ticks() - start) > gen_prof.timeout)
      break;
  }
}

static void gen_check(uint32 which);   //v1.01g3
static uint8 gen_bode_on = 0;          //v1.01i0: a frequency response sweep drives the external generator (gen_bode_*)

static uint32 gen_send_cmd(uint32 which)
{
  char line[GEN_CMD_LEN + 32];

  if(!gen_ext || !gen_prof.cmd[gen_ch][which][0])
    return(0);

  //v1.01g0: host on / off as the profile needs, device set up when just plugged in
  gen_host_sync();

  if(!gen_link_ok())
    return(0);

  gen_format(line, sizeof(line), gen_prof.cmd[gen_ch][which]);

  //v1.01g3: longer than the generator takes (max_len counts the line end too)
  if(gen_prof.max_len && ((gs_len(line) + gs_len(gen_prof.eol)) > gen_prof.max_len))
  {
    glog_begin();
    glog_s("NOT SENT, longer than max_len: ");
    glog_s(line);
    glog_end();
    return(0);
  }

  if(gen_uses_host())
  {
    uint32 k = gs_len(line);

    //Old answers away, the command with its line end in one go
    gen_host_reply(0);
    gs_copy(&line[k], gen_prof.eol, sizeof(line) - k);

    if(!usb_host_write((const uint8 *)line, gs_len(line)))
      return(0);

    gen_host_reply(gen_prof.reply);
  }
  else
  {
    usb_CDC_send_text(line);
    usb_CDC_send_text(gen_prof.eol);
    usb_CDC_in_ep_callback();

    //v1.01g2: also into the generator log
    glog_begin();
    glog_s("PC TX: ");
    glog_s(line);
    glog_end();
  }

  //Time for the generator to take the command
  if(gen_prof.delay)
    timer0_delay(gen_prof.delay);

  //v1.01g3: read back and compare when the profile can
  //v1.01i0: not during a frequency response sweep (every point would wait for the answer)
#if 0
  if(gen_uses_host() && gen_prof.rcmd[gen_ch][which][0])
#endif
  if(gen_uses_host() && gen_prof.rcmd[gen_ch][which][0] && !gen_bode_on)
    gen_check(which);

  return(1);
}

//All the settings of the channel, then on (output switched on)
static void gen_send_all(void)
{
  gen_send_cmd(GC_WAVE);
  gen_send_cmd(GC_FREQ);
  gen_send_cmd(GC_AMPL);
  gen_send_cmd(GC_OFFSET);
  gen_send_cmd(GC_DUTY);
  gen_send_cmd(GC_PHASE);
}

//------------------------------------------------------------------------------
//Values for the generator button on the top bar (scope_generator_settings)

uint32 gen_top_freq(void)
{
  gen_ensure_loaded();
  return(gen_ext ? gen_es[gen_ch].freq : fpgasettings.gen_freq);
}

uint32 gen_top_duty(void)
{
  return(gen_ext ? gen_es[gen_ch].duty : fpgasettings.gen_duty);
}

uint32 gen_top_enable(void)
{
  return(gen_ext ? gen_es[gen_ch].enable : fpgasettings.gen_enable);
}

uint32 gen_is_external(void)
{
  return(gen_ext);
}

//v1.01g4: link state for "Ext" on the generator button
uint32 gen_top_link(void)
{
  return(gen_ext ? gen_link_state() : 0);
}

//------------------------------------------------------------------------------
//v1.01i0: the frequency response view (bode.c) with the external generator. When an external profile is chosen in the
//generator menu, its link is ready and the profile has a freq= command, the sweep sets the frequency with it (whole Hz,
//as the menu) instead of the calibration pin; wave, amplitude and offset stay as in the menu. The output is switched
//on for the sweep. gen_bode_end puts the menu frequency (and the off state) back.
static uint32 gen_bode_freq_saved = 0;
static uint8  gen_bode_en_saved   = 0;

//1 when the sweep uses the external generator (then it is on and set up)
uint32 gen_bode_begin(void)
{
  GENEXTSTATE *es;

  gen_ensure_loaded();

  if(!gen_ext || !gen_prof.cmd[gen_ch][GC_FREQ][0])
    return(0);

  gen_host_sync();

  if(!gen_link_ok())
    return(0);

  es = &gen_es[gen_ch];

  if(!gen_bode_on)
  {
    gen_bode_freq_saved = es->freq;
    gen_bode_en_saved   = es->enable;
  }

  gen_bode_on = 1;

  if(!es->enable)
  {
    es->enable = 1;
    gen_send_all();
    gen_send_cmd(GC_ON);

    glog_line("Frequency response: external generator switched on");
  }

  return(1);
}

//The frequency of a point; 0 when the command could not be sent (link lost)
uint32 gen_bode_set_freq(uint32 hz)
{
  if(!gen_bode_on)
    return(0);

  gen_es[gen_ch].freq = hz;

  return(gen_send_cmd(GC_FREQ));
}

//The highest frequency of the profile (freq_max=), 0 none
uint32 gen_bode_freq_max(void)
{
  return(gen_prof.freq_max);
}

//End of the sweep use: the menu frequency again, off when it was off
void gen_bode_end(void)
{
  GENEXTSTATE *es = &gen_es[gen_ch];

  if(!gen_bode_on)
    return;

  gen_bode_on = 0;
  es->freq    = gen_bode_freq_saved;

  gen_send_cmd(GC_FREQ);

  if(!gen_bode_en_saved)
  {
    es->enable = 0;
    gen_send_cmd(GC_OFF);
  }
}

//------------------------------------------------------------------------------
//Settings sector 709: word 245 magic when an external profile is chosen, 246..251 its file name (12 characters,
//2 per word), 252 the channel

#define GEN_SETTINGS_MAGIC   0x4745

void gen_settings_save(uint16 *w)
{
  uint32 i;
  const char *f = gen_ext ? gen_prof.file : gen_saved_file;

  for(i = 0; i < 11; i++)
    w[i] = 0;

  //v1.01g3: word 253: the Log / Comm switch of the diagnostics
  w[8] = gen_log_menu ? 1 : 0;

  //v1.01g6: words 254, 255: the memory positions saved from the scope (with an external profile only)
  if(f[0])
  {
    w[9]  = gen_mem_used & 0xFFFF;
    w[10] = gen_mem_used >> 16;
  }

  if(!f[0])
    return;

  w[0] = GEN_SETTINGS_MAGIC;

  for(i = 0; (i < 12) && f[i]; i++)
  {
    if(i & 1)
      w[1 + (i >> 1)] |= (uint16)((uint8)f[i] << 8);
    else
      w[1 + (i >> 1)] |= (uint8)f[i];

    if(!f[i + 1])
      break;
  }

  w[7] = gen_ch;
}

void gen_settings_load(const uint16 *w)
{
  uint32 i;

  gen_ext = 0;
  gen_ch  = 0;
  gen_saved_file[0] = 0;
  gen_saved_pending = 0;
  gen_ext_defaults();

  //v1.01g3: word 253 (0 in older settings: off)
  gen_log_menu = (w[8] == 1) ? 1 : 0;

  if(w[0] != GEN_SETTINGS_MAGIC)
    return;

  for(i = 0; i < 12; i++)
  {
    gen_saved_file[i] = (char)((i & 1) ? (w[1 + (i >> 1)] >> 8) : (w[1 + (i >> 1)] & 0xFF));

    if(!gen_saved_file[i])
      break;
  }

  gen_saved_file[12] = 0;
  gen_ch = (w[7] == 1) ? 1 : 0;
  gen_saved_pending = (gen_saved_file[0] != 0);

  //v1.01g6: marks of the saved memory positions
  gen_mem_used = w[9] | ((uint32)w[10] << 16);
}

//------------------------------------------------------------------------------
//Drawing of the generator menu

static uint32 gen_menu_height(void)
{
  return((GEN_ROW_H * (1 + gen_nitems)) + 1);
}

GEN_NOINLINE static void gen_draw_box(uint32 x, uint32 y, uint32 w, uint32 frame)
{
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rounded_rect(x, y, w, 22, 2);
  display_set_fg_color(frame);
  display_draw_rounded_rect(x, y, w, 22, 2);
}

//Text cut to the width of a box (font_3 about 8 pixels per character)
GEN_NOINLINE static void gen_text_cut(uint32 x, uint32 y, const char *s, uint32 maxchars)
{
  char   t[GEN_NAME_LEN];
  uint32 n;

  gs_copy(t, s, sizeof(t));

  n = gs_len(t);

  if(n > maxchars)
    t[maxchars] = 0;

  display_text(x, y, t);
}

uint32 usb_host_debug(void);   //usb_host.c, temporary diagnostics
uint32 usb_host_stats(void);

//v1.01h1: the on / off switch: always for the internal generator; external: power= of the profile, else only when it
//has an on or off command
static uint32 gen_has_power(void)
{
  uint32 c;

  if(!gen_ext)
    return(1);

  if(gen_prof.power != 2)
    return(gen_prof.power);

  for(c = 0; c < 2; c++)
    if(gen_prof.cmd[c][GC_ON][0] || gen_prof.cmd[c][GC_OFF][0])
      return(1);

  return(0);
}

//v1.01h1: width of the source box (room for the channel box and the switch)
static uint32 gen_src_w(void)
{
  uint32 two = gen_ext && (gen_prof.channels == 2);

  if(gen_has_power())
    return(two ? 110 : 148);

  return(two ? 160 : 200);
}

static void gs_text_trim_c(uint32 x, uint32 y, uint32 w, uint32 h, const char *text);

static void gen_draw_source_row(void)
{
  char   dbg[] = "D=00 E=0";
  char   cnt[] = "T00 E00 R00";
  uint32 x = GEN_MENU_XPOS;
  uint32 y = GEN_MENU_YPOS;
  uint32 frame;
  const char *name;

  display_set_font(&font_3);

  //Source box: grey for the internal generator, green / red = link to the external one there / not there
  //v1.01g0: orange = a USB device is plugged into the scope but it could not be set up
  if(!gen_ext)
    frame = GREY_COLOR;
  else
    frame = (gen_link_state() == 1) ? GREEN_COLOR : (gen_link_state() == 2) ? ORANGE_COLOR : RED_COLOR;

#if 0 //v1.01h1: the widths without the power switch, the name centred
  gen_draw_box(x + 8, y + 17, (gen_ext && (gen_prof.channels == 2)) ? 110 : 148, frame);
#endif
  gen_draw_box(x + 8, y + 17, gen_src_w(), frame);

  name = gen_ext ? gen_prof.name : "Internal";

#if 0 //v1.01g3: the counters are in the log window now, the box shows the generator's name again (colour = state)
  //Temporary: while the host link is not ready show DEVCTL (hex) and the failed step instead of the name
  if(gen_uses_host() && (gen_link_state() != 1))
  {
    uint32 v = usb_host_debug();
    const char *hex = "0123456789ABCDEF";

    dbg[2] = hex[(v >> 4) & 0x0F];
    dbg[3] = hex[v & 0x0F];
    dbg[7] = hex[(v >> 8) & 0x0F];
    name = dbg;
  }
  else if(gen_uses_host())
  {
    //Temporary: T = commands sent, E = send errors, R = bytes received from the generator
    uint32 v = usb_host_stats();
    uint32 i;

    for(i = 0; i < 3; i++)
    {
      uint32 x2 = (v >> (8 * i)) & 0xFF;

      cnt[1 + (4 * i)] = '0' + (x2 / 10);
      cnt[2 + (4 * i)] = '0' + (x2 % 10);
    }

    name = cnt;
  }
#endif
  (void)dbg;
  (void)cnt;

  display_set_fg_color(WHITE_COLOR);
#if 0 //v1.01h1: centred in the box; the channel box and the power switch by gen_src_w / gen_has_power
  gen_text_cut(x + 12, y + 20, name, (gen_ext && (gen_prof.channels == 2)) ? 11 : 15);

  //Channel of a two channel generator
  if(gen_ext && (gen_prof.channels == 2))
  {
    gen_draw_box(x + 122, y + 17, 36, ORANGE_COLOR);
    display_set_fg_color(WHITE_COLOR);
    display_text(x + 127, y + 20, gen_ch ? "CH2" : "CH1");
  }

  //Power slide button
  scope_display_slide_button(x + 162, y + 17, gen_top_enable(), GREEN_COLOR);
#endif
  display_set_font(&font_3);
  gs_text_trim_c(x + 8, y + 17, gen_src_w(), 22, name);

  //Channel of a two channel generator
  if(gen_ext && (gen_prof.channels == 2))
  {
    uint32 cx = x + 8 + gen_src_w() + 4;

    gen_draw_box(cx, y + 17, 36, ORANGE_COLOR);
    display_set_fg_color(WHITE_COLOR);
    gs_text_c(cx, y + 17, 36, 22, gen_ch ? "CH2" : "CH1");
  }

  //Power slide button (not for a generator without on / off)
  if(gen_has_power())
    scope_display_slide_button(x + 162, y + 17, gen_top_enable(), GREEN_COLOR);
}

//v1.01g9: width of the Wave box: the longest wave name (font_3) + margins, 40 .. 142
extern DISPLAYDATA displaydata;
static uint32 gs_text_w(const char *text);

static void gs_text_c(uint32 x, uint32 y, uint32 w, uint32 h, const char *text);
static void gs_button(uint32 x, uint32 y, uint32 w, uint32 h, const char *text, uint32 fill, uint32 edge, uint32 textcolor, PFONTDATA font);

static uint32 gen_wave_box_w(void)
{
  uint32 i, w = 0, tw;

  display_set_font(&font_3);

  for(i = 0; i < gen_prof.nwaves; i++)
  {
    tw = gs_text_w(gen_prof.wavename[i]);

    if(tw > w)
      w = tw;
  }

  w += 14;

  return((w < 40) ? 40 : (w > 142) ? 142 : w);
}

//v1.01h0: a text without its leading / trailing blanks, centred in a box (x, y, w, h) in the current font
static void gs_text_trim_c(uint32 x, uint32 y, uint32 w, uint32 h, const char *text)
{
  char   t[32];
  uint32 n;

  while(*text == ' ')
    text++;

  gs_copy(t, text, sizeof(t));
  n = gs_len(t);

  while(n && (t[n - 1] == ' '))
    t[--n] = 0;

  gs_text_c(x, y, w, h, t);
}

//v1.01h0: Ampl / Offset: - left of the value box, + right of it, 30 px, font_4
#define GEN_MINUS_X       60
#define GEN_VAL_X         94
#define GEN_VAL_W         80
#define GEN_PLUS_X        178

static void gen_draw_pm(uint32 x, uint32 y)
{
#if 0 //v1.01h1: font_5, 32 x 30
  gs_button(x + GEN_MINUS_X, y + 15, 30, 26, "-", 0x00303030, GREY_COLOR, WHITE_COLOR, &font_4);
  gs_button(x + GEN_PLUS_X, y + 15, 30, 26, "+", 0x00303030, GREY_COLOR, WHITE_COLOR, &font_4);
#endif
  gs_button(x + GEN_MINUS_X - 2, y + 13, 32, 30, "-", 0x00303030, GREY_COLOR, WHITE_COLOR, &font_5);
  gs_button(x + GEN_PLUS_X, y + 13, 32, 30, "+", 0x00303030, GREY_COLOR, WHITE_COLOR, &font_5);
}

//v1.01g9: - and + (one step) in the place of the preset box of Ampl / Offset
#define GEN_STEP_PLUS_X   187

#if 0 //v1.01h0: replaced by gen_draw_pm (- left, + right of the value)
static void gen_draw_steps(uint32 x, uint32 y)
{
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(x + 164, y + 16, 46, 25);
  gen_draw_box(x + 164, y + 17, 20, GREY_COLOR);
  gen_draw_box(x + GEN_STEP_PLUS_X, y + 17, 20, GREY_COLOR);
  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(x + 171, y + 20, "-");
  display_text(x + GEN_STEP_PLUS_X + 6, y + 20, "+");
}
#endif

static void gen_draw_item_row(uint32 slot, uint32 item)
{
  uint32 x = GEN_MENU_XPOS;
  uint32 y = GEN_MENU_YPOS + (slot * GEN_ROW_H);
  char   buffer[24];
  GENEXTSTATE *es = &gen_es[gen_ch];

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);

  switch(item)
  {
    case GI_WAVE:
      display_text(x + 10, y + 20, "Wave");
#if 0 //v1.01g9: as wide as the longest wave name
      gen_draw_box(x + 65, y + 17, 142, WHITE_COLOR);
#endif
      gen_draw_box(x + 65, y + 17, gen_wave_box_w(), WHITE_COLOR);
      display_set_fg_color((gen_ext && (es->bad & (1 << GC_WAVE))) ? RED_COLOR : WHITE_COLOR);   //v1.01g3: red = generator has another value
#if 0 //v1.01h0: centred in the box
      gen_text_cut(x + 70, y + 20, (es->wave < gen_prof.nwaves) ? gen_prof.wavename[es->wave] : "-", 16);
#endif
      display_set_font(&font_3);
      gs_text_trim_c(x + 65, y + 17, gen_wave_box_w(), 22, (es->wave < gen_prof.nwaves) ? gen_prof.wavename[es->wave] : "-");
      break;

    case GI_FREQ:
      display_text(x + 10, y + 20, "Freq");
      gen_draw_box(x + 65, y + 17, 92, GREEN_COLOR);
      gen_draw_box(x + 165, y + 17, 42, GREY_COLOR);
      display_set_fg_color((gen_ext && (es->bad & (1 << GC_FREQ))) ? RED_COLOR : WHITE_COLOR);   //v1.01g3: red = generator has another value
      make_freq_to_long_text(buffer, gen_ext ? es->freq : fpgasettings.gen_freq);
      display_text(x + 68, y + 20, buffer);
      display_set_fg_color(WHITE_COLOR);
      display_text(x + 169, y + 20, "1 kHz");
      break;

    case GI_DUTY:
      display_text(x + 10, y + 20, "Duty");
      gen_draw_box(x + 90, y + 17, 42, YELLOW_COLOR);
      gen_draw_box(x + 165, y + 17, 42, GREY_COLOR);
      display_set_fg_color((gen_ext && (es->bad & (1 << GC_DUTY))) ? RED_COLOR : WHITE_COLOR);   //v1.01g3: red = generator has another value
      make_value_to_text(buffer, gen_ext ? es->duty : fpgasettings.gen_duty, '%');
      display_text(x + 95, y + 20, buffer);
      display_set_fg_color(WHITE_COLOR);
      display_text(x + 175, y + 20, "50%");
      break;

    case GI_AMPL:
      display_text(x + 10, y + 20, "Ampl");
#if 0 //v1.01h0: - | value | +, the value centred
      gen_draw_box(x + 65, y + 17, 92, RED_COLOR);
      gen_draw_box(x + 165, y + 17, 42, GREY_COLOR);
      display_set_fg_color((gen_ext && (es->bad & (1 << GC_AMPL))) ? RED_COLOR : WHITE_COLOR);   //v1.01g3: red = generator has another value
      make_volt_to_long_text(buffer, es->ampl);
      display_text(x + 80, y + 20, buffer);
      display_set_fg_color(WHITE_COLOR);
      gen_draw_steps(x, y);
#endif
      gen_draw_box(x + GEN_VAL_X, y + 17, GEN_VAL_W, RED_COLOR);
      display_set_fg_color((gen_ext && (es->bad & (1 << GC_AMPL))) ? RED_COLOR : WHITE_COLOR);
      make_volt_to_long_text(buffer, es->ampl);
      display_set_font(&font_3);
      gs_text_trim_c(x + GEN_VAL_X, y + 17, GEN_VAL_W, 22, buffer);
      gen_draw_pm(x, y);
      break;

    case GI_OFFSET:
      display_text(x + 10, y + 20, "Offset");
#if 0 //v1.01h0: - | value | +, the value centred
      gen_draw_box(x + 65, y + 17, 92, BLUE_COLOR);
      gen_draw_box(x + 165, y + 17, 42, GREY_COLOR);
      display_set_fg_color((gen_ext && (es->bad & (1 << GC_OFFSET))) ? RED_COLOR : WHITE_COLOR);   //v1.01g3: red = generator has another value
      buffer[0] = '-';
      make_volt_to_long_text(&buffer[1], (es->offset < 0) ? -es->offset : es->offset);
      display_text(x + 76, y + 20, (es->offset < 0) ? buffer : &buffer[1]);
      display_set_fg_color(WHITE_COLOR);
      gen_draw_steps(x, y);
#endif
      gen_draw_box(x + GEN_VAL_X, y + 17, GEN_VAL_W, BLUE_COLOR);
      display_set_fg_color((gen_ext && (es->bad & (1 << GC_OFFSET))) ? RED_COLOR : WHITE_COLOR);
      {
        char  *vb = &buffer[1];

        make_volt_to_long_text(vb, (es->offset < 0) ? -es->offset : es->offset);

        //The minus right before the number (no blanks between)
        while(*vb == ' ')
          vb++;

        if(es->offset < 0)
        {
          *--vb = '-';
        }

        display_set_font(&font_3);
        gs_text_trim_c(x + GEN_VAL_X, y + 17, GEN_VAL_W, 22, vb);
      }
      gen_draw_pm(x, y);
      break;

    case GI_PHASE:
      display_text(x + 10, y + 20, "Phase");
      gen_draw_box(x + 65, y + 17, 92, ORANGE_COLOR);
      gen_draw_box(x + 165, y + 17, 42, GREY_COLOR);
      display_set_fg_color((gen_ext && (es->bad & (1 << GC_PHASE))) ? RED_COLOR : WHITE_COLOR);   //v1.01g3: red = generator has another value
      make_value_to_text(buffer, es->phase, 176);   //176 is the degree sign
      display_text(x + 100, y + 20, buffer);
      display_set_fg_color(WHITE_COLOR);
      display_text(x + 182, y + 20, "0");
      display_character(x + 190, y + 20, 176);
      break;
  }
}

//The whole menu into displaybuffertmp (on the screen part that was under the menu, saved in displaybuffer1)
static void gen_draw_menu_tmp(void)
{
  uint32 h = gen_menu_height();
  uint32 xstart = GEN_MENU_XPOS + 10;
  uint32 xend   = GEN_MENU_XPOS + GEN_MENU_WIDTH - 10;
  uint32 i;

  display_set_screen_buffer(displaybuffertmp);

  //What was under the full size menu (the part below a shorter menu shows it again)
  display_set_source_buffer(displaybuffer1);
  display_copy_rect_to_screen(GEN_MENU_XPOS, GEN_MENU_YPOS, GEN_MENU_WIDTH, GEN_MENU_HEIGHT);

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(GEN_MENU_XPOS, GEN_MENU_YPOS, GEN_MENU_WIDTH, h);

  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rect(GEN_MENU_XPOS, GEN_MENU_YPOS, GEN_MENU_WIDTH, h);

  //Lines between the rows
  display_set_fg_color(BLACK_COLOR);

  for(i = 1; i <= gen_nitems; i++)
    display_draw_horz_line(GEN_MENU_YPOS + (i * GEN_ROW_H) - 2, xstart, xend);

  display_set_bg_color(DARKGREY_COLOR);

  gen_draw_source_row();

  for(i = 0; i < gen_nitems; i++)
    gen_draw_item_row(i + 1, gen_items[i]);

  //v1.01g4: side panel of an external generator (or the screen under it)
  gen_panel_draw_tmp();
}

//Open: slide the menu in
void gen_menu_open(void)
{
  gen_ensure_loaded();

  //v1.01g0: USB Host on for a generator on the scope's USB port
  gen_host_sync();

  //v1.01g3: just connected: the menu takes the generator's values
  gen_link_watch();

  //v1.01g4: the screen under the side panel, into the free part of displaybuffer1 (the menu's part is saved there by
  //the caller)
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer1);
  display_copy_rect_from_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);

  gen_build_items();
  gen_draw_menu_tmp();

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_slide_top_rect_onto_screen(GEN_MENU_XPOS, GEN_MENU_YPOS, GEN_MENU_WIDTH, gen_menu_height(), 56415);

  //v1.01g4: the side panel at once
  if(gen_ext)
    display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);
}

//Redraw after a change (rows may come or go), without flicker
static void gen_menu_redraw(void)
{
  gen_build_items();
  gen_draw_menu_tmp();

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(GEN_MENU_XPOS, GEN_MENU_YPOS, GEN_MENU_WIDTH, GEN_MENU_HEIGHT);
  display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);   //v1.01g4: side panel (or what was under it)
}

//------------------------------------------------------------------------------
//List left of the menu (source, wave form). Returns the chosen index, -1 for a touch outside.

#if 0 //v1.01g9: plain rows; replaced below by separate framed buttons with a description line
#define GEN_LIST_W        180
#define GEN_LIST_ROW_H    26
#define GEN_LIST_ROWS     13

static const char *gen_list_src_name(uint32 i)
{
  return(gen_list_name[i]);
}

static const char *gen_list_wave_name(uint32 i)
{
  return(gen_prof.wavename[i]);
}

static void gen_list_draw(uint32 x, uint32 y, uint32 h, const char *title, uint32 count, const char *(*getname)(uint32), int32 current, uint32 first, uint32 paged)
{
  uint32 i, n;

  display_set_screen_buffer(displaybuffertmp);

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(x, y, GEN_LIST_W, h);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rect(x, y, GEN_LIST_W, h);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(x + 8, y + 6, (int8 *)title);

  for(i = 0; i < GEN_LIST_ROWS; i++)
  {
    n = first + i;

    if(n >= count)
      break;

    if((int32)n == current)
    {
      display_set_fg_color(ORANGE_COLOR);
      display_fill_rounded_rect(x + 4, y + 28 + (i * GEN_LIST_ROW_H), GEN_LIST_W - 8, GEN_LIST_ROW_H - 4, 2);
      display_set_fg_color(BLACK_COLOR);
    }
    else
    {
      display_set_fg_color(WHITE_COLOR);
    }

    gen_text_cut(x + 10, y + 31 + (i * GEN_LIST_ROW_H), getname(n), 19);
  }

  //Page buttons
  if(paged)
  {
    uint32 yb = y + 28 + (GEN_LIST_ROWS * GEN_LIST_ROW_H);

    gen_draw_box(x + 8, yb, 76, GREY_COLOR);
    gen_draw_box(x + 96, yb, 76, GREY_COLOR);
    display_set_fg_color(WHITE_COLOR);
    display_text(x + 30, yb + 3, "Prev");
    display_text(x + 118, yb + 3, "Next");
  }

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(x, y, GEN_LIST_W + 1, h + 1);
}

static int32 gen_list_pick(const char *title, uint32 count, const char *(*getname)(uint32), int32 current)
{
  uint32 x = GEN_MENU_XPOS - GEN_LIST_W - 2;
  uint32 y = GEN_MENU_YPOS;
  uint32 paged = (count > GEN_LIST_ROWS);
  uint32 rows = paged ? GEN_LIST_ROWS : count;
  uint32 h = 28 + (rows * GEN_LIST_ROW_H) + (paged ? 28 : 0) + 4;
  uint32 first = 0;
  int32  result = -1;

  if((current >= 0) && paged)
    first = ((uint32)current / GEN_LIST_ROWS) * GEN_LIST_ROWS;

  //Save what is under the list
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(x, y, GEN_LIST_W + 1, h + 1);

  gen_list_draw(x, y, h, title, count, getname, current, first, paged);

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    if((xtouch >= x) && (xtouch <= (x + GEN_LIST_W)) && (ytouch >= y) && (ytouch <= (y + h)))
    {
      uint32 yb = y + 28 + (GEN_LIST_ROWS * GEN_LIST_ROW_H);

      if(paged && (ytouch >= yb))
      {
        //Page buttons
        if(xtouch < (x + (GEN_LIST_W / 2)))
        {
          if(first >= GEN_LIST_ROWS)
            first -= GEN_LIST_ROWS;
        }
        else if((first + GEN_LIST_ROWS) < count)
        {
          first += GEN_LIST_ROWS;
        }

        gen_list_draw(x, y, h, title, count, getname, current, first, paged);
        tp_i2c_wait_for_touch_release();
        continue;
      }

      if(ytouch >= (y + 28))
      {
        uint32 n = first + ((ytouch - (y + 28)) / GEN_LIST_ROW_H);

        if((n < count) && (n < (first + GEN_LIST_ROWS)))
        {
          result = n;
          tp_i2c_wait_for_touch_release();
          break;
        }
      }

      tp_i2c_wait_for_touch_release();
    }
    else
    {
      //Touch outside: close without a choice
      tp_i2c_wait_for_touch_release();
      break;
    }
  }

  //Back what was under the list
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_source_buffer(displaybuffer3);
  display_copy_rect_to_screen(x, y, GEN_LIST_W + 1, h + 1);

  return(result);
}
#endif

//v1.01g9: the list: an orange title bar, each entry a framed button (gap between them), the chosen one orange, a
//second line with a description (profiles), "> Log / Comm" grey and set apart at the bottom
#define GEN_LIST_W        190
#define GEN_LIST_ROWS     9
#define GEN_LIST_TITLE_H  28

static const char *gen_list_src_name(uint32 i)
{
  return(gen_list_name[i]);
}

#if 0 //v1.01h0: the source list shows only the names
static const char *gen_list_src_desc(uint32 i)
{
  return(gen_list_desc[i]);
}
#endif

static const char *gen_list_wave_name(uint32 i)
{
  return(gen_prof.wavename[i]);
}

static uint32 gen_list_row_h(const char *(*getdesc)(uint32))
{
  return(getdesc ? 38 : 34);     //v1.01h0: 34 without a description (was 30)
}

static void gen_list_draw(uint32 x, uint32 y, uint32 h, const char *title, uint32 count, const char *(*getname)(uint32),
                          const char *(*getdesc)(uint32), int32 current, uint32 first, uint32 paged)
{
  uint32 i, n, rh = gen_list_row_h(getdesc);

  display_set_screen_buffer(displaybuffertmp);

  display_set_fg_color(0x00202020);
  display_fill_rect(x, y, GEN_LIST_W, h);
  display_set_fg_color(ORANGE_COLOR);
  display_draw_rect(x, y, GEN_LIST_W, h);

  //Title bar
  display_set_fg_color(ORANGE_COLOR);
  display_fill_rect(x + 1, y + 1, GEN_LIST_W - 2, GEN_LIST_TITLE_H - 4);
  display_set_font(&font_4);
  display_set_fg_color(BLACK_COLOR);
  gs_text_c(x, y + 1, GEN_LIST_W, GEN_LIST_TITLE_H - 4, title);

  for(i = 0; i < GEN_LIST_ROWS; i++)
  {
    uint32 by, isl, isint, sel;
    uint32 fill, edge, tcol;

    n = first + i;

    if(n >= count)
      break;

    by    = y + GEN_LIST_TITLE_H + (i * rh);
    sel   = ((int32)n == current);
    isl   = (getname(n)[0] == '>');                   //"> Log / Comm"
#if 0 //v1.01h0: the source list has no descriptions any more
    isint = (getdesc != 0) && (n == 0);               //Internal
#endif
    isint = (getname == gen_list_src_name) && (n == 0);    //Internal

    if(isl)
    {
      //Set apart: a line above
      display_set_fg_color(GREY_COLOR);
      display_draw_horz_line(by - 2, x + 8, x + GEN_LIST_W - 8);
    }

    fill = sel ? ORANGE_COLOR : isl ? 0x00282828 : isint ? 0x00283850 : 0x00303030;
    edge = sel ? ORANGE_COLOR : isl ? GREY_COLOR : isint ? 0x005070A0 : 0x00707070;
    tcol = sel ? BLACK_COLOR : isl ? 0x00A0A0A0 : WHITE_COLOR;

    display_set_fg_color(fill);
    display_fill_rounded_rect(x + 6, by + 2, GEN_LIST_W - 12, rh - 6, 3);
    display_set_fg_color(edge);
    display_draw_rounded_rect(x + 6, by + 2, GEN_LIST_W - 12, rh - 6, 3);

    display_set_font(&font_3);
    display_set_fg_color(tcol);

    if(getdesc)
    {
      gen_text_cut(x + 14, by + 5, getname(n), 20);
      display_set_font(&font_2);
      display_set_fg_color(sel ? 0x00303030 : 0x00A0A0A0);
      gen_text_cut(x + 14, by + 21, getdesc(n), 26);
    }
    else
    {
      gs_text_trim_c(x + 6, by + 2, GEN_LIST_W - 12, rh - 6, getname(n));   //v1.01h0
    }
  }

  //Page buttons
  if(paged)
  {
    uint32 yb = y + GEN_LIST_TITLE_H + (GEN_LIST_ROWS * rh);

    gs_button(x + 8, yb, 82, 26, "Prev", 0x00303030, GREY_COLOR, WHITE_COLOR, &font_3);
    gs_button(x + 100, yb, 82, 26, "Next", 0x00303030, GREY_COLOR, WHITE_COLOR, &font_3);
  }

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(x, y, GEN_LIST_W + 1, h + 1);
}

static int32 gen_list_pick(const char *title, uint32 count, const char *(*getname)(uint32), const char *(*getdesc)(uint32), int32 current)
{
  uint32 x = GEN_MENU_XPOS - GEN_LIST_W - 2;
  uint32 y = GEN_MENU_YPOS;
  uint32 rh = gen_list_row_h(getdesc);
  uint32 paged = (count > GEN_LIST_ROWS);
  uint32 rows = paged ? GEN_LIST_ROWS : count;
  uint32 h = GEN_LIST_TITLE_H + (rows * rh) + (paged ? 30 : 0) + 4;
  uint32 first = 0;
  int32  result = -1;

  if((current >= 0) && paged)
    first = ((uint32)current / GEN_LIST_ROWS) * GEN_LIST_ROWS;

  //Save what is under the list
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(x, y, GEN_LIST_W + 1, h + 1);

  gen_list_draw(x, y, h, title, count, getname, getdesc, current, first, paged);

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    if((xtouch >= x) && (xtouch <= (x + GEN_LIST_W)) && (ytouch >= y) && (ytouch <= (y + h)))
    {
      uint32 yb = y + GEN_LIST_TITLE_H + (GEN_LIST_ROWS * rh);

      if(paged && (ytouch >= yb))
      {
        if(xtouch < (x + (GEN_LIST_W / 2)))
        {
          if(first >= GEN_LIST_ROWS)
            first -= GEN_LIST_ROWS;
        }
        else if((first + GEN_LIST_ROWS) < count)
        {
          first += GEN_LIST_ROWS;
        }

        gen_list_draw(x, y, h, title, count, getname, getdesc, current, first, paged);
        tp_i2c_wait_for_touch_release();
        continue;
      }

      if(ytouch >= (y + GEN_LIST_TITLE_H))
      {
        uint32 n = first + ((ytouch - (y + GEN_LIST_TITLE_H)) / rh);

        if((n < count) && (n < (first + GEN_LIST_ROWS)))
        {
          result = n;
          tp_i2c_wait_for_touch_release();
          break;
        }
      }

      tp_i2c_wait_for_touch_release();
    }
    else
    {
      //Touch outside: close without a choice
      tp_i2c_wait_for_touch_release();
      break;
    }
  }

  //Back what was under the list
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_source_buffer(displaybuffer3);
  display_copy_rect_to_screen(x, y, GEN_LIST_W + 1, h + 1);

  return(result);
}

//------------------------------------------------------------------------------
//Number entry with the generator keyboard. flag: the open flag of the keyboard title (freqmenuopen ...)

//v1.01g9: keyboard mode for the external generator (menu.c draws, statemachine.c takes only the active keys):
//0 = as before (internal generator, hold-off), GEN_KB_FREQ digits + k M, GEN_KB_VOLT digits + comma + mV / V,
//GEN_KB_VOLTS the same with +/-, GEN_KB_INT digits only
uint8 gen_kb_mode   = 0;
uint8 gen_kb_unit_v = 1;     //volt modes: 1 = V, 0 = mV

//Key index 0..19 (4 rows of 5: 7 8 9 m k / 4 5 6 u M / 1 2 3 n G / 0 , +/- p T) usable in the mode
uint32 gen_kb_key_ok(uint32 k)
{
  //Digits: 7 8 9 / 4 5 6 / 1 2 3 / 0
  uint32 digit = (k < 15) ? ((k % 5) < 3) : (k == 15);

  switch(gen_kb_mode)
  {
    case GEN_KB_FREQ:  return(digit || (k == 4) || (k == 9));
    case GEN_KB_VOLT:  return(digit || (k == 16) || (k == 3) || (k == 8));
    case GEN_KB_VOLTS: return(digit || (k == 16) || (k == 17) || (k == 3) || (k == 8));
    case GEN_KB_INT:   return(digit);
  }

  return(1);
}

//Volt modes: comma, +/-, mV, V handled here (1 = done)
uint32 gen_kb_special(uint32 k)
{
  extern char  numbuffer[NUMBUF_MAX];
  extern uint8 numchange;

  if((gen_kb_mode != GEN_KB_VOLT) && (gen_kb_mode != GEN_KB_VOLTS))
    return(0);

  switch(k)
  {
    case 3:  gen_kb_unit_v = 0; scope_keyboard_select(); return(1);
    case 8:  gen_kb_unit_v = 1; scope_keyboard_select(); return(1);
    case 16: buffer_add_comma(); return(1);
    case 17:
      numchange = 0;
      buffer_set_sign((numbuffer[0] == '-') ? '+' : '-');
      return(1);
  }

  return(0);
}

//The entry of a volt mode in mV ("1,25" V -> 1250, "300" mV -> 300)
static int32 gen_kb_volt_mv(void)
{
  extern char  numbuffer[NUMBUF_MAX];
  extern uint8 numbuffer_len;
  int64  m = 0, div = 1;
  uint32 i, frac = 0, neg = 0;

  for(i = 0; i < numbuffer_len; i++)
  {
    char c = numbuffer[i];

    if(c == '-')
      neg = 1;
    else if(c == ',')
      frac = 1;
    else if((c >= '0') && (c <= '9') && (m < 100000000ll))
    {
      m = (m * 10) + (c - '0');

      if(frac)
        div *= 10;
    }
  }

  m = gen_kb_unit_v ? ((m * 1000) + (div / 2)) / div : (m + (div / 2)) / div;

  return(neg ? -(int32)m : (int32)m);
}

static void gen_put_u(char *d, uint32 v);

//The value in mV into the keyboard buffer as volts with the decimals of the step ("1,3")
static void gen_kb_volt_set(int32 mv, uint32 step)
{
  extern uint8 numchange;
  uint32 dec = ((step % 1000) == 0) ? 0 : ((step % 100) == 0) ? 1 : ((step % 10) == 0) ? 2 : 3;
  uint32 a = (mv < 0) ? (uint32)(-mv) : (uint32)mv;
  uint32 whole = a / 1000, frac = a % 1000, i;
  char   t[12];

  numchange = 0;
  buffer_clear();

  if(mv < 0)
    buffer_set_sign('-');

  gen_put_u(t, whole);

  for(i = 0; t[i]; i++)
    buffer_add_digit(t[i]);

  if(dec)
  {
    buffer_add_comma();

    for(i = 0; i < dec; i++)
    {
      buffer_add_digit('0' + ((frac / 100) % 10));
      frac = (frac * 10) % 1000;
    }
  }

  gen_kb_unit_v = 1;
}

//Round to the step and keep in the range
static int32 gen_step_round(int32 v, uint32 step, int32 min, int32 max)
{
  if(step > 1)
  {
    int32 h = step / 2;

    v = (v >= 0) ? ((v + h) / (int32)step) * (int32)step : -(((-v + h) / (int32)step) * (int32)step);
  }

  if(v < min)
    v = min;

  if(v > max)
    v = max;

  return(v);
}

//Range of the amplitude / offset of the profile (mV)
static void gen_ampl_range(int32 *min, int32 *max, uint32 *step)
{
  *min  = gen_prof.ampl_min;
  *max  = gen_prof.ampl_max ? (int32)gen_prof.ampl_max : 100000;
  *step = gen_prof.ampl_step ? gen_prof.ampl_step : 1;
}

static void gen_offs_range(int32 *min, int32 *max, uint32 *step)
{
  *min  = gen_prof.offs_limits ? gen_prof.offs_min : -100000;
  *max  = gen_prof.offs_limits ? gen_prof.offs_max : 100000;
  *step = gen_prof.offs_step ? gen_prof.offs_step : 1;
}

//v1.01g9: keyboard with a mode and a title line (range, step); volt modes return mV
static int32 gen_keyboard(uint8 *flag, int32 value, const char *unit);

static int32 gen_keyboard_ex(uint8 *flag, int32 value, uint32 mode, const char *title, uint32 step)
{
  extern uint8 numchange;
  int32 r;

  gen_kb_mode = mode;

  if(*flag == 0)
  {
    close_open_gen_menus(0);
    tp_i2c_wait_for_touch_release();

    display_set_destination_buffer(displaybuffer2);
    display_copy_rect_from_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

    *flag = 1;

    if((mode == GEN_KB_VOLT) || (mode == GEN_KB_VOLTS))
    {
      gen_kb_volt_set(value, step);
    }
    else
    {
      numchange = 0;
      buffer_set_number(value);
    }

    scope_open_keyboard_menu();

    //The title line: what, range and step
    if(title)
    {
      display_set_screen_buffer((uint16 *)maindisplaybuffer);
      display_set_fg_color(DARKGREY_COLOR);
      display_fill_rect(KEY_MENU_XPOS + 4, KEY_MENU_YPOS + 3, KEY_MENU_WIDTH - 8, 24);
      display_set_font(&font_3);
      display_set_fg_color(WHITE_COLOR);
      display_text(KEY_MENU_XPOS + 12, KEY_MENU_YPOS + 7, (int8 *)title);
    }
  }

  handle_keyboard_menu_touch();

  r = ((mode == GEN_KB_VOLT) || (mode == GEN_KB_VOLTS)) ? gen_kb_volt_mv() : buffer_to_int32();

  gen_kb_mode = 0;

  return(r);
}

//Title "Amplitude  0.0 .. 20.0 V  step 0.1 V" (values in mV)
static void gen_kb_title(char *t, uint32 size, const char *what, int32 min, int32 max, uint32 step)
{
  char v[16];

  gs_copy(t, what, size);
  gs_copy(t + gs_len(t), "  ", size - gs_len(t));
  make_volt_to_long_text(v, (min < 0) ? (uint32)(-min) : (uint32)min);
  if(min < 0) gs_copy(t + gs_len(t), "-", size - gs_len(t));
  gs_copy(t + gs_len(t), v, size - gs_len(t));
  gs_copy(t + gs_len(t), " .. ", size - gs_len(t));
  make_volt_to_long_text(v, (max < 0) ? (uint32)(-max) : (uint32)max);
  if(max < 0) gs_copy(t + gs_len(t), "-", size - gs_len(t));
  gs_copy(t + gs_len(t), v, size - gs_len(t));

  if(step > 1)
  {
    gs_copy(t + gs_len(t), "  step ", size - gs_len(t));
    make_volt_to_long_text(v, step);
    gs_copy(t + gs_len(t), v, size - gs_len(t));
  }
}

static int32 gen_keyboard(uint8 *flag, int32 value, const char *unit)
{
  extern uint8 numchange;

  if(*flag == 0)
  {
    close_open_gen_menus(0);

    tp_i2c_wait_for_touch_release();

    display_set_destination_buffer(displaybuffer2);
    display_copy_rect_from_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

    *flag = 1;

    //No clear of the sign by a left over "new entry" state
    numchange = 0;
    buffer_set_number(value);

    scope_open_keyboard_menu();

    //Unit of the entry under the title
    if(unit)
    {
      display_set_font(&font_3);
      display_set_fg_color(WHITE_COLOR);
      display_text(KEY_MENU_XPOS + 20, KEY_MENU_YPOS + 36, (int8 *)unit);
    }
  }

  handle_keyboard_menu_touch();

  return(buffer_to_int32());
}

//------------------------------------------------------------------------------
//Touch handling of the generator menu

static void gen_touch_source_row(void)
{
  uint32 x = GEN_MENU_XPOS;
  uint32 two = gen_ext && (gen_prof.channels == 2);

  //Source box
#if 0 //v1.01h1: by gen_src_w
  if(xtouch < (x + (two ? 120 : 158)))
#endif
  if(xtouch < (x + 8 + gen_src_w() + 2))
  {
    int32  pick;
    int32  current = 0;
    uint32 i;

    close_open_gen_menus(0);

    gen_scan_profiles();

    if(gen_ext)
    {
      for(i = 0; i < gen_list_count; i++)
      {
        if(gs_eq_nocase(gen_list_file[i], gen_prof.file))
          current = i + 1;
      }
    }

    //v1.01g7: the side panel hidden while the generator is chosen (the screen under it back), shown again after
    display_set_screen_buffer((uint16 *)maindisplaybuffer);
    display_set_source_buffer(displaybuffer1);
    display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);

    //v1.01g2: last row: the log window (with Test, Raw and the Comm settings)
    //v1.01g3: only with the switch in Diagnostics > SD & system
    gs_copy(gen_list_name[gen_list_count + 1], "> Log / Comm", GEN_NAME_LEN);
    gs_copy(gen_list_desc[0], "the scope's own generator", GEN_DESC_LEN);                  //v1.01g9
    gs_copy(gen_list_desc[gen_list_count + 1], "debugging of the profiles", GEN_DESC_LEN);

#if 0 //v1.01h0: only the names, centred
    pick = gen_list_pick("Generator", gen_list_count + (gen_log_menu ? 2 : 1), gen_list_src_name, gen_list_src_desc, current);
#endif
    pick = gen_list_pick("Generator", gen_list_count + (gen_log_menu ? 2 : 1), gen_list_src_name, 0, current);

    if(gen_log_menu && (pick == (int32)(gen_list_count + 1)))
    {
      gen_log_window();
      gen_menu_redraw();
      return;
    }

    if(pick == 0)
    {
      gen_ext = 0;
      gen_saved_file[0] = 0;
      gen_saved_pending = 0;
    }
    else if(pick > 0)
    {
      uint32 same = gen_ext && gs_eq_nocase(gen_prof.file, gen_list_file[pick - 1]);

      if(gen_profile_load(gen_list_file[pick - 1]))
      {
        //A new generator starts with the defaults
        if(!same)
        {
          gen_ext_defaults();
          gen_mem_used = 0;     //v1.01g6: the marks belong to the generator
          gen_mem_have = 0;     //v1.01h2: so do the data in RAM
        }

        gen_ext = 1;
        gs_copy(gen_saved_file, gen_list_file[pick - 1], sizeof(gen_saved_file));
        gen_saved_pending = 0;

        if(gen_ch >= gen_prof.channels)
          gen_ch = 0;
      }
    }

    //v1.01g0: host on / off for the new source
    gen_host_sync();

    gen_menu_redraw();
    scope_generator_settings(0);
    return;
  }

  //Channel box
#if 0 //v1.01h1: right of the source box
  if(two && (xtouch < (x + 160)))
#endif
  if(two && (xtouch < (x + 8 + gen_src_w() + 44)))
  {
    close_open_gen_menus(0);
    gen_ch ^= 1;
    gen_menu_redraw();
    scope_generator_settings(0);
    tp_i2c_wait_for_touch_release();
    return;
  }

  //Power (v1.01h1: not without the switch)
  if(!gen_has_power())
  {
    tp_i2c_wait_for_touch_release();
    return;
  }

  close_open_gen_menus(0);

  if(!gen_ext)
  {
    fpgasettings.gen_enable ^= 1;
    fpga_on_off_generator();
  }
  else
  {
    gen_es[gen_ch].enable ^= 1;

    if(gen_es[gen_ch].enable)
    {
      gen_send_all();
      gen_send_cmd(GC_ON);
    }
    else
    {
      gen_send_cmd(GC_OFF);
    }
  }

  gen_menu_redraw();
  tp_i2c_wait_for_touch_release();
  scope_generator_settings(0);
}

static void gen_touch_item_row(uint32 item)
{
  uint32 x = GEN_MENU_XPOS;
  uint32 preset = (xtouch >= (x + 163));
  GENEXTSTATE *es = &gen_es[gen_ch];
  int32  v;
  uint32 cmd = GC_COUNT;

  switch(item)
  {
    case GI_WAVE:
    {
      int32 pick;

      close_open_gen_menus(0);
      pick = gen_list_pick("Wave", gen_prof.nwaves, gen_list_wave_name, 0, es->wave);

      if(pick >= 0)
      {
        es->wave = pick;
        cmd = GC_WAVE;
      }
      break;
    }

    case GI_FREQ:
    {
      uint32 fmax = gen_ext ? (gen_prof.freq_max ? gen_prof.freq_max : 0x7FFFFFFF) : GEN_f_MAX;

      if(preset)
      {
        close_open_gen_menus(0);
        v = 1000;
        tp_i2c_wait_for_touch_release();
      }
      else
      {
        if(gen_ext)   //v1.01g9: digits, k, M
          v = gen_keyboard_ex(&freqmenuopen, (int32)es->freq, GEN_KB_FREQ, "Frequency (Hz, k, M)", 1);
        else
          v = gen_keyboard(&freqmenuopen, (int32)fpgasettings.gen_freq, "Hz");
      }

      if(v < 0)
        v = 0;

      if((uint32)v > fmax)
        v = fmax;

      if(gen_ext)
      {
        es->freq = v;
        cmd = GC_FREQ;
      }
      else
      {
        fpgasettings.gen_freq = v;
        fpga_set_generator_freq(fpgasettings.gen_freq);
      }
      break;
    }

    case GI_DUTY:
      if(preset)
      {
        close_open_gen_menus(0);
        v = 50;
        tp_i2c_wait_for_touch_release();
      }
      else
      {
        if(gen_ext)   //v1.01g9: digits only
          v = gen_keyboard_ex(&dutymenuopen, (int32)es->duty, GEN_KB_INT, "Duty  0 .. 100 %", 1);
        else
          v = gen_keyboard(&dutymenuopen, (int32)fpgasettings.gen_duty, "%");
      }

      if(v < 0)
        v = 0;

      if(v > 100)
        v = 100;

      if(gen_ext)
      {
        es->duty = v;
        cmd = GC_DUTY;
      }
      else
      {
        fpgasettings.gen_duty = v;
        fpga_set_generator_duty(fpgasettings.gen_duty);
      }
      break;

    case GI_AMPL:
#if 0 //v1.01g9: - / + by one step instead of the 1 V preset, the keyboard in V / mV, the value rounded to the step
      if(preset)
      {
        close_open_gen_menus(0);
        v = 1000;
        tp_i2c_wait_for_touch_release();
      }
      else
      {
        v = gen_keyboard(&amplmenuopen, es->ampl, "mV");
      }

      if(v < 0)
        v = 0;

      if(gen_prof.ampl_max && ((uint32)v > gen_prof.ampl_max))
        v = gen_prof.ampl_max;
#endif
      {
        int32  mn, mx;
        uint32 st;
        char   tt[64];

        gen_ampl_range(&mn, &mx, &st);

#if 0 //v1.01h0: - left of the value, + right of it
        if(preset)
        {
          close_open_gen_menus(0);
          v = (int32)es->ampl + ((xtouch >= (x + GEN_STEP_PLUS_X)) ? (int32)st : -(int32)st);
          tp_i2c_wait_for_touch_release();
        }
#endif
        if((xtouch < (x + GEN_VAL_X - 2)) || (xtouch >= (x + GEN_PLUS_X - 2)))
        {
          close_open_gen_menus(0);
          v = (int32)es->ampl + ((xtouch >= (x + GEN_PLUS_X - 2)) ? (int32)st : -(int32)st);
          tp_i2c_wait_for_touch_release();
        }
        else
        {
          gen_kb_title(tt, sizeof(tt), "Amplitude", mn, mx, st);
          v = gen_keyboard_ex(&amplmenuopen, es->ampl, GEN_KB_VOLT, tt, st);
        }

        v = gen_step_round(v, st, mn, mx);
      }

      es->ampl = v;
      cmd = GC_AMPL;
      break;

    case GI_OFFSET:
#if 0 //v1.01g9: - / + by one step instead of the 0 V preset, the keyboard in V / mV with a sign
      if(preset)
      {
        close_open_gen_menus(0);
        v = 0;
        tp_i2c_wait_for_touch_release();
      }
      else
      {
        v = gen_keyboard(&offsetmenuopen, es->offset, "mV");
      }
#endif
      {
        int32  mn, mx;
        uint32 st;
        char   tt[64];

        gen_offs_range(&mn, &mx, &st);

#if 0 //v1.01h0: - left of the value, + right of it
        if(preset)
        {
          close_open_gen_menus(0);
          v = es->offset + ((xtouch >= (x + GEN_STEP_PLUS_X)) ? (int32)st : -(int32)st);
          tp_i2c_wait_for_touch_release();
        }
#endif
        if((xtouch < (x + GEN_VAL_X - 2)) || (xtouch >= (x + GEN_PLUS_X - 2)))
        {
          close_open_gen_menus(0);
          v = es->offset + ((xtouch >= (x + GEN_PLUS_X - 2)) ? (int32)st : -(int32)st);
          tp_i2c_wait_for_touch_release();
        }
        else
        {
          gen_kb_title(tt, sizeof(tt), "Offset", mn, mx, st);
          v = gen_keyboard_ex(&offsetmenuopen, es->offset, GEN_KB_VOLTS, tt, st);
        }

        v = gen_step_round(v, st, mn, mx);
      }

      es->offset = v;
      cmd = GC_OFFSET;
      break;

    case GI_PHASE:
      if(preset)
      {
        close_open_gen_menus(0);
        v = 0;
        tp_i2c_wait_for_touch_release();
      }
      else
      {
        v = gen_keyboard_ex(&phasemenuopen, es->phase, GEN_KB_INT, "Phase  0 .. 359 degree", 1);   //v1.01g9
      }

      if(v < 0)
        v = 0;

      es->phase = (uint32)v % 360;
      cmd = GC_PHASE;
      break;
  }

  if(cmd != GC_COUNT)
    gen_send_cmd(cmd);

  gen_menu_redraw();
  scope_generator_settings(0);
}

void gen_menu_touch_loop(void)
{
  uint32 last_link = gen_link_state();
  uint32 last_poll = timer0_get_ticks();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
    {
      //v1.01g0: plug in / out of the generator, shown by the colour of the source box
      if(gen_uses_host() && ((timer0_get_ticks() - last_poll) >= 50))
      {
        last_poll = timer0_get_ticks();
        usb_host_poll();
        glog_tick();   //v1.01g2

        if(gen_link_state() != last_link)
        {
          last_link = gen_link_state();
          gen_link_watch();     //v1.01g3: values read from the generator when it became ready
          gen_menu_redraw();
          scope_generator_settings(0);
        }

        //v1.01g4: live values of the side panel (every second)
        gen_panel_tick();
      }

      continue;
    }

    //v1.01g4: touch on the side panel
    if(gen_ext && (xtouch >= GPN_X) && (xtouch <= (GPN_X + GPN_W)) && (ytouch >= GPN_Y) && (ytouch <= (gpn_stat_y + GPN_STAT_H + 4)))   //v1.01g8: the drawn height
    {
      if(!scopesettings.waveviewmode)
        gen_panel_touch();

      tp_i2c_wait_for_touch_release();
      continue;
    }

    if((xtouch >= GEN_MENU_XPOS) && (xtouch <= (GEN_MENU_XPOS + GEN_MENU_WIDTH)) && (ytouch >= GEN_MENU_YPOS) && (ytouch <= (GEN_MENU_YPOS + gen_menu_height())))
    {
      uint32 slot = (ytouch - GEN_MENU_YPOS) / GEN_ROW_H;

      //Not in the saved wave view (as before)
      if(scopesettings.waveviewmode)
      {
        tp_i2c_wait_for_touch_release();
        continue;
      }

      if(slot == 0)
        gen_touch_source_row();
      else if(slot <= gen_nitems)
        gen_touch_item_row(gen_items[slot - 1]);
      else
        tp_i2c_wait_for_touch_release();
    }
    else
    {
      //Touch outside the menu: close
      tp_i2c_wait_for_touch_release();

      //v1.01g5: measuring off, the generator back to its normal mode
      gen_panel_close();

      close_open_gen_menus(1);

      //v1.01g4: and the side panel's place
      display_set_screen_buffer((uint16 *)maindisplaybuffer);
      display_set_source_buffer(displaybuffer1);
      display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);
      return;
    }
  }
}

//==============================================================================
//v1.01g2: generator log. Lines with the time (ms) in RAM (window) and in \gen_log\gen_log_NNN.txt (a new file for each
//USB Host session, NNN = highest + 1, nothing is overwritten). The file is written in blocks (every 2 s, when the
//buffer is full, when the host stops and when the log window closes). Only from the main loop and menus.
//==============================================================================

#if 0 //v1.01k8: the whole connection of the logic analyzer in the window (Dusan)
#define GLOG_LINES        200
#endif
#define GLOG_LINES        600
#define GLOG_W            61          //characters per window line
#define GLOG_CUR          200         //one log line before it is split for the window
#define GLOG_FILEBUF      4096

#if 0 //v1.01g6: whole lines now (moved left / right in the window)
static char   glog_ring[GLOG_LINES][GLOG_W + 1];
#endif
static char   glog_ring[GLOG_LINES][GLOG_CUR + 1];
static uint32 glog_head = 0;          //next line to write
static uint32 glog_count = 0;
static uint32 glog_seq = 0;           //changes with every line (window redraw)
static char   glog_cur[GLOG_CUR + 1];
static uint32 glog_len = 0;
static char   glog_fbuf[GLOG_FILEBUF];
static uint32 glog_flen = 0;
static uint32 glog_last_flush = 0;
static uint32 glog_file_no = 0;       //0 = no file for this session yet
static uint32 glog_session = 0;
uint32 glog_file_only = 0;            //v1.01k5: 1 = lines only into the file (errors also into the window)

GEN_NOINLINE static void glog_put(char c)
{
  if(glog_len < GLOG_CUR)
    glog_cur[glog_len++] = c;
}

GEN_NOINLINE void glog_s(const char *text)
{
  while(text && *text)
    glog_put(*text++);
}

GEN_NOINLINE void glog_hex(uint32 value, uint32 digits)
{
  static const char hex[] = "0123456789ABCDEF";
  int32 i;

  for(i = (int32)digits - 1; i >= 0; i--)
    glog_put(hex[(value >> (4 * i)) & 0x0F]);
}

GEN_NOINLINE void glog_dec(int32 value)
{
  char   t[12];
  uint32 n = 0;
  uint32 v;

  if(value < 0)
  {
    glog_put('-');
    v = (uint32)(-value);
  }
  else
  {
    v = (uint32)value;
  }

  do
  {
    t[n++] = '0' + (v % 10);
    v /= 10;
  } while(v);

  while(n)
    glog_put(t[--n]);
}

GEN_NOINLINE void glog_hexbytes(const uint8 *data, uint32 n)
{
  uint32 i;

  for(i = 0; i < n; i++)
  {
    glog_put(' ');
    glog_hex(data[i], 2);
  }
}

//Text with the control characters shown as \r \n or a dot
GEN_NOINLINE void glog_text(const uint8 *data, uint32 n)
{
  uint32 i;

  for(i = 0; i < n; i++)
  {
    uint8 c = data[i];

    if(c == '\r')
      glog_s("\\r");
    else if(c == '\n')
      glog_s("\\n");
    else if((c >= 32) && (c < 127))
      glog_put(c);
    else
      glog_put('.');
  }
}

#if 0 //v1.01g3: ms modulo 100 s jumped back (44901 -> 14971)
//A new line: the time in ms (5 digits) first
GEN_NOINLINE void glog_begin(void)
{
  uint32 t = timer0_get_ticks() % 100000;
  char   d[6];
  int32  i;

  for(i = 4; i >= 0; i--)
  {
    d[i] = '0' + (t % 10);
    t /= 10;
  }

  d[5] = 0;
  glog_len = 0;
  glog_s(d);
  glog_put(' ');
}
#endif

//v1.01g3: a new line: the time since the start in seconds with ms, 10 characters ("  4123.456 ")
#define GLOG_TIME_W   10

GEN_NOINLINE void glog_begin(void)
{
  uint32 t   = timer0_get_ticks();
  uint32 sec = (t / 1000) % 100000;
  uint32 ms  = t % 1000;
  char   d[GLOG_TIME_W + 1];
  int32  i;

  for(i = 4; i >= 0; i--)
  {
    d[i] = (sec || (i == 4)) ? ('0' + (sec % 10)) : ' ';
    sec /= 10;
  }

  d[5] = '.';
  d[6] = '0' + (ms / 100);
  d[7] = '0' + ((ms / 10) % 10);
  d[8] = '0' + (ms % 10);
  d[9] = ' ';
  d[10] = 0;

  glog_len = 0;
  glog_s(d);
}

static void glog_file_add(const char *text, uint32 n)
{
  uint32 i;

  if((glog_flen + n + 2) > GLOG_FILEBUF)
    glog_flush();

  for(i = 0; (i < n) && (glog_flen < (GLOG_FILEBUF - 2)); i++)
    glog_fbuf[glog_flen++] = text[i];

  glog_fbuf[glog_flen++] = '\r';
  glog_fbuf[glog_flen++] = '\n';
}

GEN_NOINLINE void glog_end(void)
{
  uint32 pos = 0;

  glog_cur[glog_len] = 0;

  //File: the whole line
  glog_file_add(glog_cur, glog_len);

  //v1.01k5: details only into the file (logic analyzer while connecting), errors also on the screen
  if(glog_file_only)
  {
    uint32 k, err = 0;

    for(k = 0; (k + 2) < glog_len; k++)
    {
      if(((glog_cur[k] == 'E') && (glog_cur[k + 1] == 'R') && (glog_cur[k + 2] == 'R')) ||
         ((glog_cur[k] == 'F') && (glog_cur[k + 1] == 'A') && (glog_cur[k + 2] == 'I')))
      {
        err = 1;
        break;
      }
    }

    if(!err)
    {
      glog_len = 0;
      return;
    }
  }

#if 0 //v1.01g6: the window line is the whole line, not split
  //Window: split into lines of GLOG_W characters, the following parts indented
  while(pos < glog_len)
  {
    char  *l = glog_ring[glog_head];
    uint32 n = 0;

    if(pos)
    {
      for(n = 0; n < GLOG_TIME_W; n++)
        l[n] = ' ';
    }

    while((n < GLOG_W) && (pos < glog_len))
      l[n++] = glog_cur[pos++];

    l[n] = 0;

    glog_head = (glog_head + 1) % GLOG_LINES;

    if(glog_count < GLOG_LINES)
      glog_count++;
  }
#endif
  //v1.01g6: the whole line into the window's ring
  {
    char *l = glog_ring[glog_head];

    for(pos = 0; pos < glog_len; pos++)
      l[pos] = glog_cur[pos];

    l[pos] = 0;

    glog_head = (glog_head + 1) % GLOG_LINES;

    if(glog_count < GLOG_LINES)
      glog_count++;
  }

  glog_seq++;
  glog_len = 0;
}

GEN_NOINLINE void glog_line(const char *text)
{
  glog_begin();
  glog_s(text);
  glog_end();
}

//A new file for the next lines (USB Host start)
void glog_session_start(void)
{
  glog_flush();
  glog_file_no = 0;
  glog_session = 1;
}

//v1.01j0: the folder and the start of the file names (the logic analyzer page logs into \logic_log\logic_log_NNN.txt)
static const char *glog_dir = "\\gen_log";
static const char *glog_pre = "gen_log_";

void glog_set_target(const char *dir, const char *prefix)
{
  glog_flush();
  glog_dir = dir;
  glog_pre = prefix;
}

#if 0 //v1.01j0: folder and name from glog_dir / glog_pre
//Number of the next \gen_log\gen_log_NNN.txt
static uint32 glog_next_number(void)
{
  DIR     dir;
  FILINFO fno;
  uint32  max = 0, n, k;
  static const char pre[] = "gen_log_";

  f_mkdir("\\gen_log");

  if(f_opendir(&dir, "\\gen_log") != FR_OK)
    return(1);
#endif
//Number of the next <glog_dir>\<glog_pre>NNN.txt
static uint32 glog_next_number(void)
{
  DIR     dir;
  FILINFO fno;
  uint32  max = 0, n, k;
  const char *pre = glog_pre;

  f_mkdir(glog_dir);

  if(f_opendir(&dir, glog_dir) != FR_OK)
    return(1);

  while((f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    for(k = 0; pre[k] && (gs_lower(fno.fname[k]) == pre[k]); k++)
      ;

    if(pre[k])
      continue;

    for(n = 0; (fno.fname[k] >= '0') && (fno.fname[k] <= '9') && (n < 100000); k++)
      n = (n * 10) + (fno.fname[k] - '0');

    if(n > max)
      max = n;
  }

  f_closedir(&dir);

  return(max + 1);
}

void glog_flush(void)
{
  FIL    fp;
  UINT   done;
  char   path[40];
  char  *p;
  uint32 n, d;

  glog_last_flush = timer0_get_ticks();

  if(!glog_flen)
    return;

  //First block of a session: the file number
  if(!glog_file_no)
    glog_file_no = glog_next_number();

#if 0 //v1.01j0
  gs_copy(path, "\\gen_log\\gen_log_", sizeof(path));
#endif
  gs_copy(path, glog_dir, sizeof(path));
  gs_copy(path + gs_len(path), "\\", sizeof(path) - gs_len(path));
  gs_copy(path + gs_len(path), glog_pre, sizeof(path) - gs_len(path));
  p = path + gs_len(path);

  //3 digits at least
  n = glog_file_no;
  d = (n >= 1000) ? ((n >= 10000) ? 5 : 4) : 3;
  p += d;
  *p = 0;

  while(d--)
  {
    *--p = '0' + (n % 10);
    n /= 10;
  }

  gs_copy(path + gs_len(path), ".txt", 5);

  if(f_open(&fp, path, FA_OPEN_APPEND | FA_WRITE) == FR_OK)
  {
    f_write(&fp, glog_fbuf, glog_flen, &done);
    f_close(&fp);
  }

  glog_flen = 0;
}

void glog_tick(void)
{
  if(glog_flen && ((timer0_get_ticks() - glog_last_flush) >= 2000))
    glog_flush();
}

//v1.01i9: the log lines for other windows (logic analyzer page): back 0 = the newest, 0 when there is no such line
const char *glog_get_line(uint32 back)
{
  if(back >= glog_count)
    return(0);

  return(glog_ring[(glog_head + GLOG_LINES - 1 - back) % GLOG_LINES]);
}

//v1.01k8: the window lines away (Clear in the logic analyzer log; the file keeps them)
void glog_clear_window(void)
{
  glog_count = 0;
  glog_seq++;
}

//v1.01i9: changes with every new line (redraw)
uint32 glog_get_seq(void)
{
  return(glog_seq);
}

//==============================================================================
//v1.01g2: send a free text (Test / Raw): the line end of the profile added, the answer read and logged for the
//profile's timeout (at least 300 ms)

static void gen_send_text(const char *text)
{
  char line[GEN_CMD_LEN + 16];
  uint32 k;

  if(!gen_ext)
  {
    glog_line("No external generator chosen");
    return;
  }

  gs_copy(line, text, GEN_CMD_LEN);
  k = gs_len(line);
  gs_copy(&line[k], gen_prof.eol, sizeof(line) - k);

  if(gen_uses_host())
  {
    uint8  b[64];
    uint32 start, wait = (gen_prof.timeout > 300) ? gen_prof.timeout : 300;

    gen_host_sync();

    if(!gen_link_ok())
    {
      glog_line("Not sent: generator not ready (frame not green)");
      return;
    }

    //Old data away, send, then everything that comes back is logged by usb_host_read
    while(usb_host_read(b, sizeof(b)) > 0)
      ;

    if(!usb_host_write((const uint8 *)line, gs_len(line)))
      return;

    start = timer0_get_ticks();

    while((timer0_get_ticks() - start) < wait)
      usb_host_read(b, sizeof(b));

    glog_begin();
    glog_s("(end of the answer time, ");
    glog_dec(wait);
    glog_s(" ms)");
    glog_end();
  }
  else
  {
    if(!gen_link_ok())
    {
      glog_line("Not sent: no USB serial link to the PC");
      return;
    }

    usb_CDC_send_text(line);
    usb_CDC_in_ep_callback();

    glog_begin();
    glog_s("PC TX: ");
    glog_text((const uint8 *)line, gs_len(line));
    glog_end();
  }
}

//==============================================================================
//v1.01g2: profile file: the line settings written back (baud, format, eol, delay, reply, timeout), the old file kept
//as .bak. Other lines and comments stay as they are; missing keys go before the first [section].

static char gen_save_buf[GEN_FILE_BUF_SIZE + 512];

static void gen_eol_text(char *d, const char *eol)
{
  while(*eol)
  {
    if(*eol == '\n')      { *d++ = '\\'; *d++ = 'n'; }
    else if(*eol == '\r') { *d++ = '\\'; *d++ = 'r'; }
    else                  *d++ = *eol;

    eol++;
  }

  *d = 0;
}

static void gen_put_u(char *d, uint32 v)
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
}

static uint32 gen_profile_save_comm(void)
{
  static const char *keys[6] = { "baud", "format", "eol", "delay", "reply", "timeout" };
  char   vals[6][16];
  uint32 done[6] = { 0, 0, 0, 0, 0, 0 };
  FIL    fp;
  UINT   got = 0, wr;
  char   path[GEN_FILE_LEN + 16], bak[GEN_FILE_LEN + 16];
  char  *src, *line, *o = gen_save_buf, *oe = gen_save_buf + sizeof(gen_save_buf) - 2;
  uint32 global = 1, i, k, inserted = 0;

  gen_put_u(vals[0], gen_prof.baud);
  gs_copy(vals[1], gen_prof.format, 16);
  gen_eol_text(vals[2], gen_prof.eol);
  gen_put_u(vals[3], gen_prof.delay);
  gs_copy(vals[4], gen_prof.reply ? "line" : "none", 16);
  gen_put_u(vals[5], gen_prof.timeout);

  gs_copy(path, "\\generators\\", sizeof(path));
  k = gs_len(path);
  gs_copy(&path[k], gen_prof.file, sizeof(path) - k);

  if(f_open(&fp, path, FA_READ) != FR_OK)
    return(0);

  if(f_read(&fp, gen_file_buf, GEN_FILE_BUF_SIZE, &got) != FR_OK)
    got = 0;

  f_close(&fp);
  gen_file_buf[got] = 0;

  //Line by line into gen_save_buf
  src = gen_file_buf;

  while(*src && (o < oe))
  {
    char  *e;
    char  *kp;
    uint32 replaced = 0;

    line = src;

    for(e = src; *e && (*e != '\n'); e++)
      ;

    src = (*e == '\n') ? e + 1 : e;

    //Key of the line (blanks first left out)
    for(kp = line; (*kp == ' ') || (*kp == '\t'); kp++)
      ;

    if(*kp == '[')
    {
      //Before the first section: the keys not in the file yet
      if(global && !inserted)
      {
        for(i = 0; i < 6; i++)
        {
          if(!done[i])
          {
            for(k = 0; keys[i][k] && (o < oe); k++) *o++ = keys[i][k];
            if(o < oe) *o++ = '=';
            for(k = 0; vals[i][k] && (o < oe); k++) *o++ = vals[i][k];
            if(o < oe) *o++ = '\r';
            if(o < oe) *o++ = '\n';
            done[i] = 1;
          }
        }

        inserted = 1;
      }

      global = 0;
    }
    else if(global)
    {
      for(i = 0; i < 6; i++)
      {
        k = gs_len(keys[i]);

        if(gs_prefix_nocase(kp, keys[i], k) && ((kp[k] == '=') || (kp[k] == ' ') || (kp[k] == '\t')))
        {
          char *q;

          for(q = kp + k; (*q == ' ') || (*q == '\t'); q++)
            ;

          if(*q != '=')
            continue;

          for(k = 0; keys[i][k] && (o < oe); k++) *o++ = keys[i][k];
          if(o < oe) *o++ = '=';
          for(k = 0; vals[i][k] && (o < oe); k++) *o++ = vals[i][k];
          if(o < oe) *o++ = '\r';
          if(o < oe) *o++ = '\n';
          done[i] = 1;
          replaced = 1;
          break;
        }
      }
    }

    if(!replaced)
    {
      for(; (line < src) && (o < oe); line++)
        *o++ = *line;
    }
  }

  //No section at all: missing keys at the end
  for(i = 0; i < 6; i++)
  {
    if(!done[i])
    {
      for(k = 0; keys[i][k] && (o < oe); k++) *o++ = keys[i][k];
      if(o < oe) *o++ = '=';
      for(k = 0; vals[i][k] && (o < oe); k++) *o++ = vals[i][k];
      if(o < oe) *o++ = '\r';
      if(o < oe) *o++ = '\n';
    }
  }

  //Old file as .bak (an older .bak goes)
  gs_copy(bak, path, sizeof(bak));
  k = gs_len(bak);

  if((k > 4) && (bak[k - 4] == '.'))
    gs_copy(&bak[k - 4], ".bak", 5);
  else
    gs_copy(&bak[k], ".bak", sizeof(bak) - k);

  f_unlink(bak);

  if(f_rename(path, bak) != FR_OK)
    return(0);

  if(f_open(&fp, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
    return(0);

  if((f_write(&fp, gen_save_buf, o - gen_save_buf, &wr) != FR_OK) || (wr != (UINT)(o - gen_save_buf)))
  {
    f_close(&fp);
    return(0);
  }

  f_close(&fp);
  return(1);
}

#if 0 //v1.01g5: log and Comm windows of g2..g4, replaced below (bigger, drag scroll, centred texts)
//==============================================================================
//v1.01g2: log window left of the generator menu, buttons Test, Raw, Comm, Clear, Up, Down, Close

#define GLW_X        4
#define GLW_Y        48
#define GLW_W        498
#define GLW_H        392
#define GLW_ROWS     20
#define GLW_ROW_H    16
#define GLW_TEXT_Y   (GLW_Y + 26)
#define GLW_BTN_Y    (GLW_Y + GLW_H - 34)
#if 0 //v1.01g3: 9 buttons now
#define GLW_BTN_W    66
#endif
#define GLW_BTN_W    50
#define GLW_BTN_GAP  4

static uint32 glw_back = 0;     //lines back from the newest (0 = follow)

#if 0 //v1.01g4: Extra moved to the side panel of the menu
#define GLW_BTNS     9
static const char *glw_btn[GLW_BTNS] = { "Test", "Read", "Raw", "Extra", "Comm", "Clear", "Up", "Down", "Close" };
#endif
#define GLW_BTNS     8
static const char *glw_btn[GLW_BTNS] = { "Test", "Read", "Raw", "Comm", "Clear", "Up", "Down", "Close" };

static void glw_frame(const char *title)
{
  display_set_screen_buffer(displaybuffertmp);

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(GLW_X, GLW_Y, GLW_W, GLW_H);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rect(GLW_X, GLW_Y, GLW_W, GLW_H);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(GLW_X + 8, GLW_Y + 5, (int8 *)title);
}

static void glw_show(void)
{
  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(GLW_X, GLW_Y, GLW_W + 1, GLW_H + 1);
}

static void glw_draw(void)
{
  char   title[64];
  uint32 i, n, first, idx;

  gs_copy(title, "Generator log  ", sizeof(title));
  gs_copy(title + gs_len(title), gen_ext ? gen_prof.name : "Internal", sizeof(title) - gs_len(title));

  if(glog_file_no)
  {
    char num[12];

    gen_put_u(num, glog_file_no);
    gs_copy(title + gs_len(title), "   file gen_log_", sizeof(title) - gs_len(title));
    gs_copy(title + gs_len(title), num, sizeof(title) - gs_len(title));
  }

  glw_frame(title);

  //The lines: the newest at the bottom
  n = (glog_count < GLW_ROWS) ? glog_count : GLW_ROWS;

  if(glw_back > (glog_count - n))
    glw_back = glog_count - n;

  first = glog_count - n - glw_back;

  display_set_font(&font_0);

  for(i = 0; i < n; i++)
  {
    const char *l;

    idx = (glog_head + GLOG_LINES - glog_count + first + i) % GLOG_LINES;
    l = glog_ring[idx];

#if 0 //v1.01g3: time 10 characters wide now
    //Colours: TX yellow, RX green, errors red, the rest white
    if(l[6] == 'T' && l[7] == 'X')
      display_set_fg_color(YELLOW_COLOR);
    else if(l[6] == 'R' && l[7] == 'X' && l[8] == ' ' && l[9] != 'E')
      display_set_fg_color(GREEN_COLOR);
    else if(gs_prefix_nocase(&l[6], "ERROR", 5) || gs_prefix_nocase(&l[6], "RX ERROR", 8) || gs_prefix_nocase(&l[6], "TX ERROR", 8) || gs_prefix_nocase(&l[6], "Serial set up FAILED", 20) || gs_prefix_nocase(&l[6], "Unknown", 7))
      display_set_fg_color(RED_COLOR);
    else
      display_set_fg_color(WHITE_COLOR);

#endif
    //Colours: TX yellow, RX green, errors red, the rest white (v1.01g3: after the 10 character time; OK green)
    {
      const char *m = &l[GLOG_TIME_W];

      if((m[0] == 'T') && (m[1] == 'X') && (m[2] == ' '))
        display_set_fg_color(YELLOW_COLOR);
      else if(((m[0] == 'R') && (m[1] == 'X') && (m[2] == ' ')) || gs_prefix_nocase(m, "CHECK OK", 8) || gs_prefix_nocase(m, "READ ", 5))
        display_set_fg_color(GREEN_COLOR);
      else if(gs_prefix_nocase(m, "ERROR", 5) || gs_prefix_nocase(m, "RX ERROR", 8) || gs_prefix_nocase(m, "TX ERROR", 8) ||
              gs_prefix_nocase(m, "Serial set up FAILED", 20) || gs_prefix_nocase(m, "Unknown", 7) || gs_prefix_nocase(m, "MISMATCH", 8) ||
              gs_prefix_nocase(m, "NOT SENT", 8))
        display_set_fg_color(RED_COLOR);
      else
        display_set_fg_color(WHITE_COLOR);
    }

    display_text(GLW_X + 6, GLW_TEXT_Y + (i * GLW_ROW_H), (int8 *)l);
  }

  //Buttons
  display_set_font(&font_3);

  for(i = 0; i < GLW_BTNS; i++)
  {
    uint32 x = GLW_X + 6 + (i * (GLW_BTN_W + GLW_BTN_GAP));

    gen_draw_box(x, GLW_BTN_Y, GLW_BTN_W, (i == (GLW_BTNS - 1)) ? RED_COLOR : GREY_COLOR);
    display_set_fg_color(WHITE_COLOR);
    display_text(x + 6, GLW_BTN_Y + 3, (int8 *)glw_btn[i]);
  }

  //Scrolled back: the Up button orange
  if(glw_back)
  {
    display_set_fg_color(ORANGE_COLOR);
    display_draw_rounded_rect(GLW_X + 6 + (5 * (GLW_BTN_W + GLW_BTN_GAP)), GLW_BTN_Y, GLW_BTN_W, 22, 2);   //v1.01g4: Up is the 6th
  }

  glw_show();
}

//------------------------------------------------------------------------------
//Comm window (same place): line settings of this generator

#define GCW_ROW_Y(r)   (GLW_Y + 30 + ((r) * 36))
#define GCW_VAL_X      (GLW_X + 140)

static const uint32 gcw_bauds[] = { 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600 };

GEN_NOINLINE static void gcw_button(uint32 x, uint32 y, uint32 w, const char *text, uint32 on)
{
  display_set_fg_color(on ? ORANGE_COLOR : DARKGREY_COLOR);
  display_fill_rounded_rect(x, y, w, 24, 2);
  display_set_fg_color(on ? ORANGE_COLOR : GREY_COLOR);
  display_draw_rounded_rect(x, y, w, 24, 2);
  display_set_fg_color(on ? BLACK_COLOR : WHITE_COLOR);
  display_text(x + 6, y + 4, (int8 *)text);
}

GEN_NOINLINE static void gcw_value_row(uint32 r, const char *label, uint32 v)
{
  char t[12];

  display_set_fg_color(WHITE_COLOR);
  display_text(GLW_X + 10, GCW_ROW_Y(r) + 4, (int8 *)label);

  gcw_button(GCW_VAL_X, GCW_ROW_Y(r), 30, "<", 0);
  gen_put_u(t, v);
  gen_draw_box(GCW_VAL_X + 36, GCW_ROW_Y(r) + 1, 100, GREEN_COLOR);
  display_set_fg_color(WHITE_COLOR);
  display_text(GCW_VAL_X + 44, GCW_ROW_Y(r) + 4, (int8 *)t);
  gcw_button(GCW_VAL_X + 142, GCW_ROW_Y(r), 30, ">", 0);
}

//Text of the profile's USB mode for the title
static const char *uh_usb_text(void)
{
  static char t[24];

  gs_copy(t, "   usb=", sizeof(t));
  gs_copy(t + gs_len(t), gen_prof.usb, sizeof(t) - gs_len(t));

  return(t);
}

static void gcw_draw(void)
{
  static const char *bits[4] = { "5", "6", "7", "8" };
  static const char *par[5]  = { "N", "E", "O", "M", "S" };
  static const char *stop[2] = { "1", "2" };
  static const char *eols[3] = { "LF", "CR+LF", "CR" };
  char   title[64];
  uint32 i, e;

  gs_copy(title, "Comm  ", sizeof(title));
  gs_copy(title + gs_len(title), gen_prof.name, sizeof(title) - gs_len(title));
  gs_copy(title + gs_len(title), uh_usb_text(), sizeof(title) - gs_len(title));
  glw_frame(title);

  display_set_font(&font_3);

  gcw_value_row(0, "Baud", gen_prof.baud);

  display_set_fg_color(WHITE_COLOR);
  display_text(GLW_X + 10, GCW_ROW_Y(1) + 4, "Data bits");
  for(i = 0; i < 4; i++)
    gcw_button(GCW_VAL_X + (i * 40), GCW_ROW_Y(1), 34, bits[i], gen_prof.format[0] == bits[i][0]);

  display_set_fg_color(WHITE_COLOR);
  display_text(GLW_X + 10, GCW_ROW_Y(2) + 4, "Parity");
  for(i = 0; i < 5; i++)
    gcw_button(GCW_VAL_X + (i * 40), GCW_ROW_Y(2), 34, par[i], gs_lower(gen_prof.format[1]) == gs_lower(par[i][0]));

  display_set_fg_color(WHITE_COLOR);
  display_text(GLW_X + 10, GCW_ROW_Y(3) + 4, "Stop bits");
  for(i = 0; i < 2; i++)
    gcw_button(GCW_VAL_X + (i * 40), GCW_ROW_Y(3), 34, stop[i], gen_prof.format[2] == stop[i][0]);

  e = ((gen_prof.eol[0] == '\r') && (gen_prof.eol[1] == '\n')) ? 1 : (gen_prof.eol[0] == '\r') ? 2 : 0;
  display_set_fg_color(WHITE_COLOR);
  display_text(GLW_X + 10, GCW_ROW_Y(4) + 4, "Line end");
  for(i = 0; i < 3; i++)
    gcw_button(GCW_VAL_X + (i * 76), GCW_ROW_Y(4), 70, eols[i], e == i);

  gcw_value_row(5, "Delay ms", gen_prof.delay);

  display_set_fg_color(WHITE_COLOR);
  display_text(GLW_X + 10, GCW_ROW_Y(6) + 4, "Answer");
  gcw_button(GCW_VAL_X, GCW_ROW_Y(6), 70, "none", !gen_prof.reply);
  gcw_button(GCW_VAL_X + 76, GCW_ROW_Y(6), 70, "line", gen_prof.reply);

  gcw_value_row(7, "Timeout ms", gen_prof.timeout);

  //Bottom: Save to the profile, Back to the log
  gcw_button(GLW_X + 6, GLW_BTN_Y, 150, "Save to profile", 0);
  gcw_button(GLW_X + GLW_W - 96, GLW_BTN_Y, 90, "Back", 0);

  display_set_fg_color(LIGHTGREY_COLOR);
  display_set_font(&font_0);
  display_text(GLW_X + 170, GLW_BTN_Y + 4, "changes work at once");

  glw_show();
}

//A number with the generator keyboard; the keyboard closed again (its own open flag)
static int32 gcw_number(int32 value, const char *unit)
{
  uint8 flag = 0;
  int32 v = gen_keyboard(&flag, value, unit);

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_source_buffer(displaybuffer2);
  display_copy_rect_to_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

  tp_i2c_wait_for_touch_release();

  return(v);
}

//Line settings changed: the chip set up again (USB Host) and logged
static void gcw_apply(uint32 line)
{
  char t[48];
  char e[8];

  gen_eol_text(e, gen_prof.eol);
  gs_copy(t, "Comm: ", sizeof(t));
  glog_begin();
  glog_s(t);
  glog_dec(gen_prof.baud);
  glog_s(" ");
  glog_s(gen_prof.format);
  glog_s(" eol ");
  glog_s(e);
  glog_s(" delay ");
  glog_dec(gen_prof.delay);
  glog_s(gen_prof.reply ? " answer line" : " answer none");
  glog_s(" timeout ");
  glog_dec(gen_prof.timeout);
  glog_end();

  if(line && gen_uses_host() && usb_host_active())
    usb_host_set_line(gen_prof.baud, gen_prof.format);
}

static uint32 gcw_step(uint32 v, const uint32 *list, uint32 n, int32 dir)
{
  uint32 i;

  if(dir > 0)
  {
    for(i = 0; i < n; i++)
      if(list[i] > v)
        return(list[i]);

    return(list[n - 1]);
  }

  for(i = n; i > 0; i--)
    if(list[i - 1] < v)
      return(list[i - 1]);

  return(list[0]);
}

static void gen_comm_window(void)
{
  gcw_draw();
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    uint32 r, xr;

    tp_i2c_read_status();

    if(!havetouch)
    {
      glog_tick();
      continue;
    }

    //Outside or Back: back to the log
    if((xtouch < GLW_X) || (xtouch > (GLW_X + GLW_W)) || (ytouch < GLW_Y) || (ytouch > (GLW_Y + GLW_H)))
    {
      tp_i2c_wait_for_touch_release();
      return;
    }

    if(ytouch >= GLW_BTN_Y)
    {
      if(xtouch >= (GLW_X + GLW_W - 96))
      {
        tp_i2c_wait_for_touch_release();
        return;
      }

      if(xtouch <= (GLW_X + 156))
      {
        if(gen_ext && gen_profile_save_comm())
          glog_line("Comm settings saved to the profile (old file .bak)");
        else
          glog_line("Comm settings NOT saved (no profile file / card)");

        gcw_draw();
      }

      tp_i2c_wait_for_touch_release();
      continue;
    }

    if(ytouch < GCW_ROW_Y(0))
    {
      tp_i2c_wait_for_touch_release();
      continue;
    }

    r  = (ytouch - GCW_ROW_Y(0)) / 36;
    xr = (xtouch > GCW_VAL_X) ? (xtouch - GCW_VAL_X) : 0xFFFF;

    if(xr == 0xFFFF)
    {
      tp_i2c_wait_for_touch_release();
      continue;
    }

    switch(r)
    {
      case 0:   //Baud
      case 5:   //Delay
      case 7:   //Timeout
      {
        uint32 *v = (r == 0) ? &gen_prof.baud : 0;
        uint32  cur = (r == 0) ? gen_prof.baud : (r == 5) ? gen_prof.delay : gen_prof.timeout;
        static const uint32 dl[] = { 0, 10, 20, 30, 50, 100, 200, 500, 1000 };
        static const uint32 tl[] = { 100, 200, 300, 500, 1000, 2000, 5000 };

        if(xr < 34)
        {
          cur = (r == 0) ? gcw_step(cur, gcw_bauds, 11, -1) : (r == 5) ? gcw_step(cur, dl, 9, -1) : gcw_step(cur, tl, 7, -1);
        }
        else if((xr >= 142) && (xr < 176))
        {
          cur = (r == 0) ? gcw_step(cur, gcw_bauds, 11, 1) : (r == 5) ? gcw_step(cur, dl, 9, 1) : gcw_step(cur, tl, 7, 1);
        }
        else if(xr < 142)
        {
          int32 n = gcw_number(cur, (r == 0) ? "Baud" : "ms");

          if(n > 0)
            cur = n;
          else if((n == 0) && (r != 0))
            cur = 0;
        }
        else
        {
          break;
        }

        (void)v;

        if(r == 0)       gen_prof.baud = cur ? cur : 9600;
        else if(r == 5)  gen_prof.delay = (cur > 5000) ? 5000 : cur;
        else             gen_prof.timeout = (cur > 10000) ? 10000 : cur;

        gcw_apply(r == 0);
        break;
      }

      case 1:   //Data bits
        if(xr < 160)
        {
          gen_prof.format[0] = '5' + (xr / 40);
          gcw_apply(1);
        }
        break;

      case 2:   //Parity
        if(xr < 200)
        {
          gen_prof.format[1] = "NEOMS"[xr / 40];
          gcw_apply(1);
        }
        break;

      case 3:   //Stop bits
        if(xr < 80)
        {
          gen_prof.format[2] = '1' + (xr / 40);
          gcw_apply(1);
        }
        break;

      case 4:   //Line end
        if(xr < 228)
        {
          uint32 e = xr / 76;

          gs_copy(gen_prof.eol, (e == 0) ? "\n" : (e == 1) ? "\r\n" : "\r", sizeof(gen_prof.eol));
          gcw_apply(0);
        }
        break;

      case 6:   //Answer
        if(xr < 152)
        {
          gen_prof.reply = (xr >= 76) ? 1 : 0;
          gcw_apply(0);
        }
        break;
    }

    gen_prof.format[3] = 0;
    gcw_draw();
    tp_i2c_wait_for_touch_release();
  }
}

#if 0 //v1.01g4: the Extra page is replaced by the side panel of the generator menu
//------------------------------------------------------------------------------
//v1.01g3: Extra page (in the log window's place): the [buttons] of the profile, 3 x 4, each sends its command

#define GXW_COLS     3
#define GXW_W        154
#define GXW_H        40
#define GXW_X(c)     (GLW_X + 8 + ((c) * (GXW_W + 8)))
#define GXW_Y(r)     (GLW_Y + 34 + ((r) * (GXW_H + 10)))

static void gxw_draw(void)
{
  char   title[64];
  uint32 i;

  gs_copy(title, "Extra  ", sizeof(title));
  gs_copy(title + gs_len(title), gen_ext ? gen_prof.name : "Internal", sizeof(title) - gs_len(title));
  glw_frame(title);

  display_set_font(&font_3);

  for(i = 0; i < gen_prof.nbtn; i++)
  {
    uint32 x = GXW_X(i % GXW_COLS), y = GXW_Y(i / GXW_COLS);

    display_set_fg_color(DARKGREY_COLOR);
    display_fill_rounded_rect(x, y, GXW_W, GXW_H, 3);
    display_set_fg_color(GREY_COLOR);
    display_draw_rounded_rect(x, y, GXW_W, GXW_H, 3);
    display_set_fg_color(WHITE_COLOR);
    display_text(x + 8, y + 6, (int8 *)gen_prof.btn_label[i]);
    display_set_fg_color(LIGHTGREY_COLOR);
    display_set_font(&font_0);
    display_text(x + 8, y + 22, (int8 *)gen_prof.btn_cmd[i]);
    display_set_font(&font_3);
  }

  if(!gen_prof.nbtn)
  {
    display_set_fg_color(WHITE_COLOR);
    display_text(GLW_X + 10, GLW_Y + 40, "No [buttons] section in the profile.");
    display_text(GLW_X + 10, GLW_Y + 60, "Example:  [buttons]  Save 0=bs0  Sweep on=br1");
  }

  //The last log line (the answer)
  if(glog_count)
  {
    display_set_font(&font_0);
    display_set_fg_color(GREEN_COLOR);
    display_text(GLW_X + 8, GLW_BTN_Y - 22, (int8 *)glog_ring[(glog_head + GLOG_LINES - 1) % GLOG_LINES]);
    display_set_font(&font_3);
  }

  gcw_button(GLW_X + GLW_W - 96, GLW_BTN_Y, 90, "Back", 0);

  glw_show();
}

static void gen_extra_window(void)
{
  gxw_draw();
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    uint32 i;

    tp_i2c_read_status();

    if(!havetouch)
    {
      glog_tick();
      continue;
    }

    if((xtouch < GLW_X) || (xtouch > (GLW_X + GLW_W)) || (ytouch < GLW_Y) || (ytouch > (GLW_Y + GLW_H)) ||
       ((ytouch >= GLW_BTN_Y) && (xtouch >= (GLW_X + GLW_W - 96))))
    {
      tp_i2c_wait_for_touch_release();
      return;
    }

    for(i = 0; i < gen_prof.nbtn; i++)
    {
      uint32 x = GXW_X(i % GXW_COLS), y = GXW_Y(i / GXW_COLS);

      if((xtouch >= x) && (xtouch <= (x + GXW_W)) && (ytouch >= y) && (ytouch <= (y + GXW_H)))
      {
        tp_i2c_wait_for_touch_release();

        glog_begin();
        glog_s("Extra: ");
        glog_s(gen_prof.btn_label[i]);
        glog_end();

        gen_send_text(gen_prof.btn_cmd[i]);
        gxw_draw();
        break;
      }
    }

    tp_i2c_wait_for_touch_release();
  }
}

#endif

//------------------------------------------------------------------------------

static void gen_log_window(void)
{
  uint32 seq, last_poll;

  //Under the window (the list is closed again here, so displaybuffer3 is free)
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(GLW_X, GLW_Y, GLW_W + 1, GLW_H + 1);

  glw_back = 0;

  if(gen_ext)
    gen_host_sync();

  glw_draw();
  seq = glog_seq;
  last_poll = timer0_get_ticks();
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
    {
      //Host looked after, what the generator sends is logged, the file written now and then
      if((timer0_get_ticks() - last_poll) >= 50)
      {
        last_poll = timer0_get_ticks();

        if(gen_uses_host() && usb_host_active())
        {
          uint8 b[64];

          usb_host_poll();
          usb_host_read(b, sizeof(b));
          gen_link_watch();     //v1.01g3
        }

        glog_tick();
      }

      if((seq != glog_seq) && !glw_back)
      {
        seq = glog_seq;
        glw_draw();
      }

      continue;
    }

    //Touch outside: close
    if((xtouch < GLW_X) || (xtouch > (GLW_X + GLW_W)) || (ytouch < GLW_Y) || (ytouch > (GLW_Y + GLW_H)))
      break;

    if(ytouch >= GLW_BTN_Y)
    {
      uint32 b = (xtouch - (GLW_X + 6)) / (GLW_BTN_W + GLW_BTN_GAP);

      //v1.01g3: Read (1) and Extra (3) added: the old numbers moved
#if 0 //v1.01g4: without Extra
      b = (b == 0) ? 0 : (b == 1) ? 10 : (b == 2) ? 1 : (b == 3) ? 11 : (b - 2);
#endif
      //v1.01g4: Test, Read, Raw, Comm, Clear, Up, Down, Close
      b = (b == 0) ? 0 : (b == 1) ? 10 : (b - 1);

      tp_i2c_wait_for_touch_release();

      if(b == 0)
      {
        //Test: the profile's query command
        if(gen_ext && gen_prof.query[0])
        {
          glog_begin();
          glog_s("Test: ");
          glog_s(gen_prof.query);
          glog_end();
          gen_send_text(gen_prof.query);
        }
        else
        {
          glog_line("Test: no query= line in the profile (e.g. query=a)");
        }
      }
      else if(b == 1)
      {
        //Raw: any text with the keyboard (full screen, so the whole screen is kept in displaybuffer4)
        char t[GEN_CMD_LEN];

        t[0] = 0;

        display_set_screen_buffer((uint16 *)maindisplaybuffer);
        display_set_destination_buffer(displaybuffer4);
        display_copy_rect_from_screen(0, 0, 800, 480);

        if(scope_text_keyboard("Raw command for the generator (line end of the profile is added)", t, GEN_CMD_LEN - 1) && t[0])
        {
          display_set_screen_buffer((uint16 *)maindisplaybuffer);
          display_set_source_buffer(displaybuffer4);
          display_copy_rect_to_screen(0, 0, 800, 480);

          glog_begin();
          glog_s("Raw: ");
          glog_s(t);
          glog_end();
          gen_send_text(t);
        }
        else
        {
          display_set_screen_buffer((uint16 *)maindisplaybuffer);
          display_set_source_buffer(displaybuffer4);
          display_copy_rect_to_screen(0, 0, 800, 480);
        }

        tp_i2c_wait_for_touch_release();
      }
      else if(b == 2)
      {
        if(gen_ext)
          gen_comm_window();
        else
          glog_line("Comm: choose an external generator first");
      }
      else if(b == 3)
      {
        //Clear the window (the file keeps everything)
        glog_count = 0;
        glw_back = 0;
      }
      else if(b == 4)
      {
        glw_back += 10;
      }
      else if(b == 5)
      {
        glw_back = (glw_back > 10) ? (glw_back - 10) : 0;
      }
      else if(b == 6)
      {
        break;
      }
      else if(b == 10)
      {
        //v1.01g3: Read: all values the profile can read, the menu takes them
        if(gen_ext && gen_uses_host())
        {
          gen_host_sync();
          gen_read_all(1);
        }
        else
        {
          glog_line("Read: only with a generator on the scope's USB (USB Host)");
        }
      }
#if 0 //v1.01g4: Extra is the side panel of the menu now
      else if(b == 11)
      {
        //v1.01g3: Extra: the [buttons] of the profile
        gen_extra_window();
      }
#endif

      seq = glog_seq;
      glw_draw();
      continue;
    }

    tp_i2c_wait_for_touch_release();
  }

  tp_i2c_wait_for_touch_release();

  //File now, then what was under the window back
  glog_flush();

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_source_buffer(displaybuffer3);
  display_copy_rect_to_screen(GLW_X, GLW_Y, GLW_W + 1, GLW_H + 1);
}
#endif

//v1.01g6: one key in a section of the profile file written (replaced, or added after the section line; the section is
//added at the end when missing). The old file as .bak. 1 when written.
static uint8 gen_set_key_delete = 0;    //v1.01h2: 1 = gen_profile_set_key removes the key (value not used)

static uint32 gen_profile_set_key(const char *section, const char *key, const char *value)
{
  FIL    fp;
  UINT   got = 0, wr;
  char   path[GEN_FILE_LEN + 16], bak[GEN_FILE_LEN + 16];
  char  *src, *o = gen_save_buf, *oe = gen_save_buf + sizeof(gen_save_buf) - 2;
  uint32 insec = 0, done = 0, found_sec = 0, k, kl = gs_len(key);

  gs_copy(path, "\\generators\\", sizeof(path));
  k = gs_len(path);
  gs_copy(&path[k], gen_prof.file, sizeof(path) - k);

  if(f_open(&fp, path, FA_READ) != FR_OK)
    return(0);

  if(f_read(&fp, gen_file_buf, GEN_FILE_BUF_SIZE, &got) != FR_OK)
    got = 0;

  f_close(&fp);
  gen_file_buf[got] = 0;

  src = gen_file_buf;

  while(*src && (o < oe))
  {
    char *line = src, *e, *kp;
    uint32 skip = 0;

    for(e = src; *e && (*e != '\n'); e++)
      ;

    src = (*e == '\n') ? e + 1 : e;

    for(kp = line; (*kp == ' ') || (*kp == '\t'); kp++)
      ;

    if(*kp == '[')
    {
      //Leaving the section without the key: add it before the next section
      if(insec && !done && !gen_set_key_delete)     //v1.01h2: nothing to add when deleting
      {
        for(k = 0; key[k] && (o < oe); k++)   *o++ = key[k];
        if(o < oe) *o++ = '=';
        for(k = 0; value[k] && (o < oe); k++) *o++ = value[k];
        if(o < oe) *o++ = '\r';
        if(o < oe) *o++ = '\n';
        done = 1;
      }

      insec = gs_prefix_nocase(kp, section, gs_len(section));

      if(insec)
        found_sec = 1;
    }
    else if(insec && !done && gs_prefix_nocase(kp, key, kl) && ((kp[kl] == '=') || (kp[kl] == ' ')) && gen_set_key_delete)
    {
      //v1.01h2: delete: the line is left out
      done = 1;
      skip = 1;
    }
    else if(insec && !done && gs_prefix_nocase(kp, key, kl) && ((kp[kl] == '=') || (kp[kl] == ' ')))
    {
      for(k = 0; key[k] && (o < oe); k++)   *o++ = key[k];
      if(o < oe) *o++ = '=';
      for(k = 0; value[k] && (o < oe); k++) *o++ = value[k];
      if(o < oe) *o++ = '\r';
      if(o < oe) *o++ = '\n';
      done = 1;
      skip = 1;
    }

    if(!skip)
    {
      for(; (line < src) && (o < oe); line++)
        *o++ = *line;
    }
  }

  //Section at the end of the file, or no section at all (v1.01h2: nothing to add when deleting)
  if(!done && !gen_set_key_delete)
  {
    if((o > gen_save_buf) && (o[-1] != '\n') && (o < oe))
    {
      *o++ = '\r';
      *o++ = '\n';
    }

    if(!found_sec)
    {
      for(k = 0; section[k] && (o < oe); k++) *o++ = section[k];
      if(o < oe) *o++ = '\r';
      if(o < oe) *o++ = '\n';
    }

    for(k = 0; key[k] && (o < oe); k++)   *o++ = key[k];
    if(o < oe) *o++ = '=';
    for(k = 0; value[k] && (o < oe); k++) *o++ = value[k];
    if(o < oe) *o++ = '\r';
    if(o < oe) *o++ = '\n';
  }

  gs_copy(bak, path, sizeof(bak));
  k = gs_len(bak);

  if((k > 4) && (bak[k - 4] == '.'))
    gs_copy(&bak[k - 4], ".bak", 5);
  else
    gs_copy(&bak[k], ".bak", sizeof(bak) - k);

  f_unlink(bak);

  if(f_rename(path, bak) != FR_OK)
    return(0);

  if(f_open(&fp, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
    return(0);

  if((f_write(&fp, gen_save_buf, o - gen_save_buf, &wr) != FR_OK) || (wr != (UINT)(o - gen_save_buf)))
  {
    f_close(&fp);
    return(0);
  }

  f_close(&fp);
  return(1);
}

//==============================================================================
//v1.01g5: log window as high as the trace area, 6 buttons over the whole width (font_5), the text moved by dragging
//the finger, a position bar on the right; Comm window with font_4, boxes sized to their values, two frames.
//==============================================================================

extern DISPLAYDATA displaydata;     //display_lib.c (current font, for the text width)

//Width of a text in the current font
GEN_NOINLINE static uint32 gs_text_w(const char *text)
{
  PFONTDATA        font = displaydata.font;
  PFONTINFORMATION info;
  uint32           w = 0;

  if(font->type != VARIABLE_WIDTH_FONT)
  {
    PFONTFIXEDWIDTHINFO fi = (PFONTFIXEDWIDTHINFO)font->fontinformation;

    return(gs_len(text) * fi->width);
  }

  while(*text)
  {
    info = check_char_in_vw_font(font->fontinformation, (uint16)(uint8)*text);

    if(info)
      w += info->fontmetrics[(uint8)*text - info->first_char].width;

    text++;
  }

  return(w);
}

//A text centred in a box (x, y, w, h) in the current font
GEN_NOINLINE static void gs_text_c(uint32 x, uint32 y, uint32 w, uint32 h, const char *text)
{
  uint32 tw = gs_text_w(text);
  uint32 th = displaydata.font->height;

  display_text(x + ((tw < w) ? ((w - tw) / 2) : 0), y + ((th < h) ? ((h - th) / 2) : 0), (int8 *)text);
}

//A button: fill, edge, centred text in the given font
GEN_NOINLINE static void gs_button(uint32 x, uint32 y, uint32 w, uint32 h, const char *text, uint32 fill, uint32 edge, uint32 textcolor, PFONTDATA font)
{
  display_set_fg_color(fill);
  display_fill_rounded_rect(x, y, w, h, 3);
  display_set_fg_color(edge);
  display_draw_rounded_rect(x, y, w, h, 3);
  display_set_font(font);
  display_set_fg_color(textcolor);
  gs_text_c(x, y, w, h, text);
}

#define GLW_X        4
#define GLW_Y        46
#define GLW_W        498
#define GLW_H        426                        //down to the bottom of the trace area
#define GLW_ROW_H    16
#define GLW_TEXT_Y   (GLW_Y + 28)
#if 0 //v1.01g6: smaller buttons (font_3)
#define GLW_BTN_H    40
#endif
#define GLW_BTN_H    30
#define GLW_BTN_Y    (GLW_Y + GLW_H - GLW_BTN_H - 6)
#if 0 //v1.01g6: room for the left / right bar
#define GLW_ROWS     ((GLW_BTN_Y - 6 - GLW_TEXT_Y) / GLW_ROW_H)
#endif
#define GLW_ROWS     ((GLW_BTN_Y - 14 - GLW_TEXT_Y) / GLW_ROW_H)
#define GLW_COLS     ((GLW_W - 24) / 8)            //v1.01g6: visible characters (font_0, 8 px)
#define GLW_HBAR_Y   (GLW_TEXT_Y + (GLW_ROWS * GLW_ROW_H) + 3)
#define GLW_BAR_X    (GLW_X + GLW_W - 12)
#define GLW_BTNS     6
#define GLW_BTN_GAP  6
#define GLW_BTN_W    ((GLW_W - 12 - ((GLW_BTNS - 1) * GLW_BTN_GAP)) / GLW_BTNS)

static uint32 glw_back = 0;     //lines back from the newest (0 = follow)
static uint32 glw_left = 0;     //v1.01g6: characters moved to the left (long lines)

static const char *glw_btn[GLW_BTNS] = { "Test", "Read", "Raw", "Comm", "Clear", "Close" };

static void glw_frame(const char *title)
{
  display_set_screen_buffer(displaybuffertmp);

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(GLW_X, GLW_Y, GLW_W, GLW_H);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rect(GLW_X, GLW_Y, GLW_W, GLW_H);

  display_set_font(&font_4);
  display_set_fg_color(WHITE_COLOR);
  display_text(GLW_X + 8, GLW_Y + 6, (int8 *)title);
}

static void glw_show(void)
{
  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(GLW_X, GLW_Y, GLW_W + 1, GLW_H + 1);
}

static void glw_draw(void)
{
  char   title[64];
  uint32 i, n, first, idx;

  gs_copy(title, "Generator log  ", sizeof(title));
  gs_copy(title + gs_len(title), gen_ext ? gen_prof.name : "Internal", sizeof(title) - gs_len(title));

  if(glog_file_no)
  {
    char num[12];

    gen_put_u(num, glog_file_no);
    gs_copy(title + gs_len(title), "   file gen_log_", sizeof(title) - gs_len(title));
    gs_copy(title + gs_len(title), num, sizeof(title) - gs_len(title));
  }

  glw_frame(title);

  //The lines: the newest at the bottom
  n = (glog_count < GLW_ROWS) ? glog_count : GLW_ROWS;

  if(glw_back > (glog_count - n))
    glw_back = glog_count - n;

  first = glog_count - n - glw_back;

  display_set_font(&font_0);

  for(i = 0; i < n; i++)
  {
    const char *l, *m;

    idx = (glog_head + GLOG_LINES - glog_count + first + i) % GLOG_LINES;
    l = glog_ring[idx];
    m = &l[GLOG_TIME_W];

    //Colours: TX yellow, RX / OK green, errors red, the rest white
    if((m[0] == 'T') && (m[1] == 'X') && (m[2] == ' '))
      display_set_fg_color(YELLOW_COLOR);
    else if(((m[0] == 'R') && (m[1] == 'X') && (m[2] == ' ')) || gs_prefix_nocase(m, "CHECK OK", 8) || gs_prefix_nocase(m, "READ ", 5))
      display_set_fg_color(GREEN_COLOR);
    else if(gs_prefix_nocase(m, "ERROR", 5) || gs_prefix_nocase(m, "RX ERROR", 8) || gs_prefix_nocase(m, "TX ERROR", 8) ||
            gs_prefix_nocase(m, "Serial set up FAILED", 20) || gs_prefix_nocase(m, "Unknown", 7) || gs_prefix_nocase(m, "MISMATCH", 8) ||
            gs_prefix_nocase(m, "NOT SENT", 8))
      display_set_fg_color(RED_COLOR);
    else
      display_set_fg_color(WHITE_COLOR);

#if 0 //v1.01g6: from the left offset, cut to the window
    display_text(GLW_X + 6, GLW_TEXT_Y + (i * GLW_ROW_H), (int8 *)l);
#endif
    {
      char   part[GLW_COLS + 1];
      uint32 len = gs_len(l), k;

      for(k = 0; (k < GLW_COLS) && ((glw_left + k) < len); k++)
        part[k] = l[glw_left + k];

      part[k] = 0;
      display_text(GLW_X + 6, GLW_TEXT_Y + (i * GLW_ROW_H), (int8 *)part);
    }
  }

  //v1.01g6: left / right bar under the text: the visible part of the longest line of the page
  {
    uint32 maxlen = 0, wbar = GLW_BAR_X - GLW_X - 12;

    for(i = 0; i < n; i++)
    {
      uint32 len = gs_len(glog_ring[(glog_head + GLOG_LINES - glog_count + first + i) % GLOG_LINES]);

      if(len > maxlen)
        maxlen = len;
    }

    display_set_fg_color(0x00202020);
    display_fill_rect(GLW_X + 6, GLW_HBAR_Y, wbar, 4);

    if(maxlen > GLW_COLS)
    {
      uint32 bw = (wbar * GLW_COLS) / maxlen;
      uint32 bx = GLW_X + 6 + ((wbar * ((glw_left < maxlen) ? glw_left : maxlen)) / maxlen);

      if((bx + bw) > (GLW_X + 6 + wbar))
        bx = GLW_X + 6 + wbar - bw;

      display_set_fg_color(glw_left ? ORANGE_COLOR : GREY_COLOR);
      display_fill_rect(bx, GLW_HBAR_Y, bw, 4);
    }
  }

  //Position bar: the visible part of all lines
  {
    uint32 top = GLW_TEXT_Y, h = GLW_ROWS * GLW_ROW_H;

    display_set_fg_color(0x00202020);
    display_fill_rect(GLW_BAR_X, top, 6, h);

    if(glog_count > n)
    {
      uint32 bh = (h * n) / glog_count;
      uint32 by = top + ((h * first) / glog_count);

      if(bh < 8)
        bh = 8;

      display_set_fg_color(glw_back ? ORANGE_COLOR : GREY_COLOR);
      display_fill_rect(GLW_BAR_X, by, 6, bh);
    }
  }

  //Buttons over the whole width, font_5, centred
  for(i = 0; i < GLW_BTNS; i++)
  {
    uint32 x = GLW_X + 6 + (i * (GLW_BTN_W + GLW_BTN_GAP));

    gs_button(x, GLW_BTN_Y, GLW_BTN_W, GLW_BTN_H, glw_btn[i], (i == (GLW_BTNS - 1)) ? 0x00A02020 : 0x00303030,
              (i == (GLW_BTNS - 1)) ? RED_COLOR : GREY_COLOR, WHITE_COLOR, &font_3);   //v1.01g6: font_3 (was font_5)
  }

  glw_show();
}

//------------------------------------------------------------------------------
//Comm window (same place): line settings of this generator, font_4, two frames

#define GCW_ROW_H      34
#define GCW_BTN_H      30
#define GCW_LBL_X      (GLW_X + 14)
#define GCW_CTL_X      (GLW_X + 150)

enum { GCH_BAUD_DN = 1, GCH_BAUD_VAL, GCH_BAUD_UP, GCH_BITS, GCH_PAR, GCH_STOP, GCH_EOL, GCH_DELAY_DN, GCH_DELAY_VAL,
       GCH_DELAY_UP, GCH_ANS, GCH_TMO_DN, GCH_TMO_VAL, GCH_TMO_UP, GCH_SAVE, GCH_BACK };

typedef struct
{
  uint16 x, y, w, h;
  uint8  kind;
  uint8  index;
} GHIT;

static GHIT   gcw_hit[40];
static uint32 gcw_nhit = 0;

static void gcw_add(uint32 x, uint32 y, uint32 w, uint32 h, uint32 kind, uint32 index)
{
  if(gcw_nhit < (sizeof(gcw_hit) / sizeof(gcw_hit[0])))
  {
    gcw_hit[gcw_nhit].x = x;
    gcw_hit[gcw_nhit].y = y;
    gcw_hit[gcw_nhit].w = w;
    gcw_hit[gcw_nhit].h = h;
    gcw_hit[gcw_nhit].kind = kind;
    gcw_hit[gcw_nhit].index = index;
    gcw_nhit++;
  }
}

static const uint32 gcw_bauds[] = { 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600 };

//Text of the profile's USB mode for the title
static const char *uh_usb_text(void)
{
  static char t[24];

  gs_copy(t, "   usb=", sizeof(t));
  gs_copy(t + gs_len(t), gen_prof.usb, sizeof(t) - gs_len(t));

  return(t);
}

//A choice button (orange filled = chosen)
static void gcw_choice(uint32 x, uint32 y, uint32 w, const char *text, uint32 on, uint32 kind, uint32 index)
{
  gs_button(x, y, w, GCW_BTN_H, text, on ? ORANGE_COLOR : 0x00303030, on ? ORANGE_COLOR : GREY_COLOR, on ? BLACK_COLOR : WHITE_COLOR, &font_4);
  gcw_add(x, y, w, GCW_BTN_H, kind, index);
}

//A value with < > ; the box as wide as the widest value ("maxtext")
static void gcw_value(uint32 y, uint32 v, const char *maxtext, uint32 kdn, uint32 kval, uint32 kup)
{
  char   t[12];
  uint32 w, x = GCW_CTL_X;

  display_set_font(&font_4);
  w = gs_text_w(maxtext) + 20;

  gcw_choice(x, y, 34, "<", 0, kdn, 0);
  x += 40;

  gen_put_u(t, v);
  gs_button(x, y, w, GCW_BTN_H, t, DARKGREY_COLOR, GREEN_COLOR, WHITE_COLOR, &font_4);
  gcw_add(x, y, w, GCW_BTN_H, kval, 0);
  x += w + 6;

  gcw_choice(x, y, 34, ">", 0, kup, 0);
}

static void gcw_label(uint32 y, const char *text)
{
  display_set_font(&font_4);
  display_set_fg_color(WHITE_COLOR);
  display_text(GCW_LBL_X, y + ((GCW_BTN_H - displaydata.font->height) / 2), (int8 *)text);
}

static void gcw_framebox(uint32 y, uint32 h, const char *title, uint32 color)
{
  display_set_fg_color(color);
  display_draw_rounded_rect(GLW_X + 6, y, GLW_W - 12, h, 4);
  display_set_font(&font_3);
  display_set_fg_color(color);
  display_text(GLW_X + 16, y + 3, (int8 *)title);
}

static void gcw_draw(void)
{
  static const char *bits[4] = { "5", "6", "7", "8" };
  static const char *par[5]  = { "N", "E", "O", "M", "S" };
  static const char *stop[2] = { "1", "2" };
  static const char *eols[3] = { "LF", "CR+LF", "CR" };
  char   title[64];
  uint32 i, e, y;

  gs_copy(title, "Comm  ", sizeof(title));
  gs_copy(title + gs_len(title), gen_prof.name, sizeof(title) - gs_len(title));
  gs_copy(title + gs_len(title), uh_usb_text(), sizeof(title) - gs_len(title));
  glw_frame(title);

  gcw_nhit = 0;

  //Frame Line: baud, data bits, parity, stop bits
  y = GLW_Y + 30;
  gcw_framebox(y, (4 * GCW_ROW_H) + 26, "Line", 0x0000C0FF);
  y += 22;

  gcw_label(y, "Baud");
  gcw_value(y, gen_prof.baud, "921600", GCH_BAUD_DN, GCH_BAUD_VAL, GCH_BAUD_UP);
  y += GCW_ROW_H;

  gcw_label(y, "Data bits");
  for(i = 0; i < 4; i++)
    gcw_choice(GCW_CTL_X + (i * 46), y, 40, bits[i], gen_prof.format[0] == bits[i][0], GCH_BITS, i);
  y += GCW_ROW_H;

  gcw_label(y, "Parity");
  for(i = 0; i < 5; i++)
    gcw_choice(GCW_CTL_X + (i * 46), y, 40, par[i], gs_lower(gen_prof.format[1]) == gs_lower(par[i][0]), GCH_PAR, i);
  y += GCW_ROW_H;

  gcw_label(y, "Stop bits");
  for(i = 0; i < 2; i++)
    gcw_choice(GCW_CTL_X + (i * 46), y, 40, stop[i], gen_prof.format[2] == stop[i][0], GCH_STOP, i);
  y += GCW_ROW_H + 14;

  //Frame Protocol: line end, delay, answer, timeout
  gcw_framebox(y, (4 * GCW_ROW_H) + 26, "Protocol", 0x0040D040);
  y += 22;

  e = ((gen_prof.eol[0] == '\r') && (gen_prof.eol[1] == '\n')) ? 1 : (gen_prof.eol[0] == '\r') ? 2 : 0;
  gcw_label(y, "Line end");
  for(i = 0; i < 3; i++)
    gcw_choice(GCW_CTL_X + (i * 86), y, 80, eols[i], e == i, GCH_EOL, i);
  y += GCW_ROW_H;

  gcw_label(y, "Delay ms");
  gcw_value(y, gen_prof.delay, "5000", GCH_DELAY_DN, GCH_DELAY_VAL, GCH_DELAY_UP);
  y += GCW_ROW_H;

  gcw_label(y, "Answer");
  gcw_choice(GCW_CTL_X, y, 80, "none", !gen_prof.reply, GCH_ANS, 0);
  gcw_choice(GCW_CTL_X + 86, y, 80, "line", gen_prof.reply, GCH_ANS, 1);
  y += GCW_ROW_H;

  gcw_label(y, "Timeout ms");
  gcw_value(y, gen_prof.timeout, "10000", GCH_TMO_DN, GCH_TMO_VAL, GCH_TMO_UP);

  //Bottom: Save to profile, Back (font_5 as the log window)
  //v1.01g6: font_3, 30 px high, width by the text (were font_5)
  gs_button(GLW_X + 6, GLW_BTN_Y, 150, GLW_BTN_H, "Save to profile", 0x00303030, GREY_COLOR, WHITE_COLOR, &font_3);
  gcw_add(GLW_X + 6, GLW_BTN_Y, 150, GLW_BTN_H, GCH_SAVE, 0);
  gs_button(GLW_X + GLW_W - 96, GLW_BTN_Y, 90, GLW_BTN_H, "Back", 0x00A02020, RED_COLOR, WHITE_COLOR, &font_3);
  gcw_add(GLW_X + GLW_W - 96, GLW_BTN_Y, 90, GLW_BTN_H, GCH_BACK, 0);

  display_set_font(&font_2);
  display_set_fg_color(0x00A0A0A0);
  display_text(GLW_X + 170, GLW_BTN_Y + 9, "changes work at once");

  glw_show();
}

//A number with the generator keyboard; the keyboard closed again (its own open flag)
static int32 gcw_number(int32 value, const char *unit)
{
  uint8 flag = 0;
#if 0 //v1.01g9: keys by the value (Hz: digits, k, M; else digits only), the unit as the title
  int32 v = gen_keyboard(&flag, value, unit);
#endif
  int32 v = gen_keyboard_ex(&flag, value, gs_eq_nocase(unit, "Hz") ? GEN_KB_FREQ : GEN_KB_INT, unit, 1);

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_source_buffer(displaybuffer2);
  display_copy_rect_to_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

  tp_i2c_wait_for_touch_release();

  return(v);
}

//Line settings changed: the chip set up again (USB Host) and logged
static void gcw_apply(uint32 line)
{
  char e[8];

  gen_eol_text(e, gen_prof.eol);
  glog_begin();
  glog_s("Comm: ");
  glog_dec(gen_prof.baud);
  glog_s(" ");
  glog_s(gen_prof.format);
  glog_s(" eol ");
  glog_s(e);
  glog_s(" delay ");
  glog_dec(gen_prof.delay);
  glog_s(gen_prof.reply ? " answer line" : " answer none");
  glog_s(" timeout ");
  glog_dec(gen_prof.timeout);
  glog_end();

  if(line && gen_uses_host() && usb_host_active())
    usb_host_set_line(gen_prof.baud, gen_prof.format);
}

static uint32 gcw_step(uint32 v, const uint32 *list, uint32 n, int32 dir)
{
  uint32 i;

  if(dir > 0)
  {
    for(i = 0; i < n; i++)
      if(list[i] > v)
        return(list[i]);

    return(list[n - 1]);
  }

  for(i = n; i > 0; i--)
    if(list[i - 1] < v)
      return(list[i - 1]);

  return(list[0]);
}

static void gen_comm_window(void)
{
  static const uint32 dl[] = { 0, 10, 20, 30, 50, 100, 200, 500, 1000 };
  static const uint32 tl[] = { 100, 200, 300, 500, 1000, 2000, 5000 };

  gcw_draw();
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    uint32 i, kind = 0, idx = 0;
    int32  n;

    tp_i2c_read_status();

    if(!havetouch)
    {
      glog_tick();
      continue;
    }

    //Outside: back to the log
    if((xtouch < GLW_X) || (xtouch > (GLW_X + GLW_W)) || (ytouch < GLW_Y) || (ytouch > (GLW_Y + GLW_H)))
    {
      tp_i2c_wait_for_touch_release();
      return;
    }

    for(i = 0; i < gcw_nhit; i++)
    {
      GHIT *h = &gcw_hit[i];

      if((xtouch >= h->x) && (xtouch <= (h->x + h->w)) && (ytouch >= h->y) && (ytouch <= (h->y + h->h)))
      {
        kind = h->kind;
        idx = h->index;
        break;
      }
    }

    tp_i2c_wait_for_touch_release();

    switch(kind)
    {
      case GCH_BACK:
        return;

      case GCH_SAVE:
        if(gen_ext && gen_profile_save_comm())
          glog_line("Comm settings saved to the profile (old file .bak)");
        else
          glog_line("Comm settings NOT saved (no profile file / card)");
        break;

      case GCH_BAUD_DN:  gen_prof.baud = gcw_step(gen_prof.baud, gcw_bauds, 11, -1); gcw_apply(1); break;
      case GCH_BAUD_UP:  gen_prof.baud = gcw_step(gen_prof.baud, gcw_bauds, 11, 1);  gcw_apply(1); break;
      case GCH_BAUD_VAL:
        n = gcw_number(gen_prof.baud, "Baud");
        if(n > 0) { gen_prof.baud = n; gcw_apply(1); }
        break;

      case GCH_BITS: gen_prof.format[0] = '5' + idx;     gcw_apply(1); break;
      case GCH_PAR:  gen_prof.format[1] = "NEOMS"[idx];  gcw_apply(1); break;
      case GCH_STOP: gen_prof.format[2] = '1' + idx;     gcw_apply(1); break;

      case GCH_EOL:
        gs_copy(gen_prof.eol, (idx == 0) ? "\n" : (idx == 1) ? "\r\n" : "\r", sizeof(gen_prof.eol));
        gcw_apply(0);
        break;

      case GCH_DELAY_DN: gen_prof.delay = gcw_step(gen_prof.delay, dl, 9, -1); gcw_apply(0); break;
      case GCH_DELAY_UP: gen_prof.delay = gcw_step(gen_prof.delay, dl, 9, 1);  gcw_apply(0); break;
      case GCH_DELAY_VAL:
        n = gcw_number(gen_prof.delay, "ms");
        if(n >= 0) { gen_prof.delay = (n > 5000) ? 5000 : n; gcw_apply(0); }
        break;

      case GCH_ANS: gen_prof.reply = idx; gcw_apply(0); break;

      case GCH_TMO_DN: gen_prof.timeout = gcw_step(gen_prof.timeout, tl, 7, -1); gcw_apply(0); break;
      case GCH_TMO_UP: gen_prof.timeout = gcw_step(gen_prof.timeout, tl, 7, 1);  gcw_apply(0); break;
      case GCH_TMO_VAL:
        n = gcw_number(gen_prof.timeout, "ms");
        if(n >= 0) { gen_prof.timeout = (n > 10000) ? 10000 : n; gcw_apply(0); }
        break;

      default:
        continue;
    }

    gen_prof.format[3] = 0;
    gcw_draw();
  }
}

//------------------------------------------------------------------------------

static void gen_log_window(void)
{
  uint32 seq, last_poll;

  //Under the window (the list is closed again here, so displaybuffer3 is free)
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(GLW_X, GLW_Y, GLW_W + 1, GLW_H + 1);

  glw_back = 0;
  glw_left = 0;     //v1.01g6

  if(gen_ext)
    gen_host_sync();

  glw_draw();
  seq = glog_seq;
  last_poll = timer0_get_ticks();
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
    {
      //Host looked after, what the generator sends is logged, the file written now and then
      if((timer0_get_ticks() - last_poll) >= 50)
      {
        last_poll = timer0_get_ticks();

        if(gen_uses_host() && usb_host_active())
        {
          uint8 b[64];

          usb_host_poll();
          usb_host_read(b, sizeof(b));
          gen_link_watch();
        }

        glog_tick();
      }

      if((seq != glog_seq) && !glw_back)
      {
        seq = glog_seq;
        glw_draw();
      }

      continue;
    }

    //Touch outside: close
    if((xtouch < GLW_X) || (xtouch > (GLW_X + GLW_W)) || (ytouch < GLW_Y) || (ytouch > (GLW_Y + GLW_H)))
      break;

    //Text area: the bar on the right = back to the newest; the bar below = back to the line starts; elsewhere the
    //text follows the finger (v1.01g6: up / down or left / right, by the first clear direction)
    if((ytouch >= GLW_TEXT_Y) && (ytouch < (GLW_BTN_Y - 4)))
    {
      if(xtouch >= (GLW_BAR_X - 14))
      {
        glw_back = 0;
        glw_draw();
        tp_i2c_wait_for_touch_release();
        continue;
      }
      else if(ytouch >= (GLW_HBAR_Y - 4))
      {
        glw_left = 0;
        glw_draw();
        tp_i2c_wait_for_touch_release();
        continue;
      }
      else
      {
        uint32 x0 = xtouch, y0 = ytouch, back0 = glw_back, left0 = glw_left;
        uint32 dir = 0;     //0 not yet, 1 up / down, 2 left / right

        while(havetouch)
        {
          int32 dx = (int32)xtouch - (int32)x0;
          int32 dy = (int32)ytouch - (int32)y0;

          if(!dir)
          {
            if((dy > 10) || (dy < -10))
              dir = 1;
            else if((dx > 10) || (dx < -10))
              dir = 2;
          }

          if(dir == 1)
          {
            int32 b = (int32)back0 + (dy / GLW_ROW_H);     //finger down = older lines

            if(b < 0)
              b = 0;

            if((uint32)b != glw_back)
            {
              glw_back = b;
              glw_draw();
            }
          }
          else if(dir == 2)
          {
            int32 l = (int32)left0 - (dx / 8);     //finger left = the end of the lines

            if(l < 0)
              l = 0;

            if(l > (GLOG_CUR - GLW_COLS))
              l = GLOG_CUR - GLW_COLS;

            if((uint32)l != glw_left)
            {
              glw_left = l;
              glw_draw();
            }
          }

          tp_i2c_read_status();
        }

        seq = glog_seq;
        continue;
      }
    }

    if(ytouch >= GLW_BTN_Y)
    {
      uint32 b = (xtouch - (GLW_X + 6)) / (GLW_BTN_W + GLW_BTN_GAP);

      tp_i2c_wait_for_touch_release();

      if(b == 0)
      {
        //Test: the profile's query command
        if(gen_ext && gen_prof.query[0])
        {
          glog_begin();
          glog_s("Test: ");
          glog_s(gen_prof.query);
          glog_end();
          gen_send_text(gen_prof.query);
        }
        else
        {
          glog_line("Test: no query= line in the profile (e.g. query=a)");
        }
      }
      else if(b == 1)
      {
        //Read: all values the profile can read, the menu takes them
        if(gen_ext && gen_uses_host())
        {
          gen_host_sync();
          gen_read_all(1);
        }
        else
        {
          glog_line("Read: only with a generator on the scope's USB (USB Host)");
        }
      }
      else if(b == 2)
      {
        //Raw: any text with the keyboard (full screen, so the whole screen is kept in displaybuffer4)
        char t[GEN_CMD_LEN];

        t[0] = 0;

        display_set_screen_buffer((uint16 *)maindisplaybuffer);
        display_set_destination_buffer(displaybuffer4);
        display_copy_rect_from_screen(0, 0, 800, 480);


        if(scope_text_keyboard("Raw command for the generator (line end of the profile is added)", t, GEN_CMD_LEN - 1) && t[0])
        {
          display_set_screen_buffer((uint16 *)maindisplaybuffer);
          display_set_source_buffer(displaybuffer4);
          display_copy_rect_to_screen(0, 0, 800, 480);

          glog_begin();
          glog_s("Raw: ");
          glog_s(t);
          glog_end();
          gen_send_text(t);
        }
        else
        {
          display_set_screen_buffer((uint16 *)maindisplaybuffer);
          display_set_source_buffer(displaybuffer4);
          display_copy_rect_to_screen(0, 0, 800, 480);
        }

        tp_i2c_wait_for_touch_release();
      }
      else if(b == 3)
      {
        if(gen_ext)
          gen_comm_window();
        else
          glog_line("Comm: choose an external generator first");
      }
      else if(b == 4)
      {
        //Clear the window (the file keeps everything)
        glog_count = 0;
        glw_back = 0;
      }
      else if(b == 5)
      {
        break;
      }

      seq = glog_seq;
      glw_draw();
      continue;
    }

    tp_i2c_wait_for_touch_release();
  }

  tp_i2c_wait_for_touch_release();

  //File now, then what was under the window back
  glog_flush();

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_source_buffer(displaybuffer3);
  display_copy_rect_to_screen(GLW_X, GLW_Y, GLW_W + 1, GLW_H + 1);
}


//==============================================================================
//v1.01g3: read back from the generator. Profile per channel: read_<item>=command and read_<item>_reply=form of the
//answer with one {key} (e.g. read_freq=cf, read_freq_reply=cf{freq_chz}). After the connection all values are read
//and the menu takes them; after every setting the value is read back and compared (log OK / MISMATCH, the value red
//in the menu). The answer ends with LF or 30 ms without a byte.
//==============================================================================

//Command out, answer in (0 = no answer). Host only.
static uint32 gen_query(const char *cmd, char *out, uint32 size)
{
  char   line[GEN_CMD_LEN + 8];
  uint8  b[64];
  uint32 n = 0, k, start, last;
  int32  r;

  out[0] = 0;

  if(!gen_uses_host() || !gen_link_ok())
    return(0);

  gs_copy(line, cmd, GEN_CMD_LEN);
  k = gs_len(line);
  gs_copy(&line[k], gen_prof.eol, sizeof(line) - k);

  //Old data away
  while(usb_host_read(b, sizeof(b)) > 0)
    ;

  if(!usb_host_write((const uint8 *)line, gs_len(line)))
    return(0);

  start = last = timer0_get_ticks();

  while(1)
  {
    uint32 now = timer0_get_ticks();

    r = usb_host_read(b, sizeof(b));

    if(r > 0)
    {
      uint32 i, end = 0;

      for(i = 0; i < (uint32)r; i++)
      {
        if((b[i] == '\n') || (b[i] == '\r'))
        {
          if(n)
            end = 1;
        }
        else if(n < (size - 1))
        {
          out[n++] = b[i];
        }
      }

      last = now;

      if(end)
        break;
    }

    //30 ms quiet after the first byte, or no answer at all within the timeout
    if(n && ((now - last) > 30))
      break;

    if((now - start) > ((gen_prof.timeout > 300) ? gen_prof.timeout : 300))
      break;
  }

  out[n] = 0;
  return(n);
}

//Value of the answer in the menu's unit (Hz, mV, %, degree, wave code). 1 when the answer fits the form.
static uint32 gen_parse_reply(const char *form, const char *reply, int64 *value)
{
  char   key[16];
  uint32 k = 0, dec = 0, neg = 0, digits = 0;
  int64  mant = 0;
  int64  mul = 1, div = 1;
  uint32 i;

  //Literal part before the {key}
  while(*form && (*form != '{'))
  {
    if(gs_lower(*form) != gs_lower(*reply))
      return(0);

    form++;
    reply++;
  }

  if(*form != '{')
    return(0);

  form++;

  while(*form && (*form != '}') && (*form != ':') && (k < (sizeof(key) - 1)))
    key[k++] = *form++;

  key[k] = 0;

  //Number: sign, digits, decimals
  while(*reply == ' ')
    reply++;

  if(*reply == '-')
  {
    neg = 1;
    reply++;
  }
  else if(*reply == '+')
  {
    reply++;
  }

  while(((*reply >= '0') && (*reply <= '9')) || ((*reply == '.') && !dec))
  {
    if(*reply == '.')
    {
      dec = 1;
    }
    else
    {
      mant = (mant * 10) + (*reply - '0');
      digits++;

      if(dec)
        dec++;
    }

    reply++;
  }

  if(!digits)
    return(0);

  //Decimals: dec - 1 digits after the point
  if(dec)
  {
    for(i = 1; i < dec; i++)
      div *= 10;
  }

  //Unit of the key to the menu's unit
  if(gs_eq_nocase(key, "freq_chz"))       div *= 100;
  else if(gs_eq_nocase(key, "freq_mhz"))  div *= 1000;
  else if(gs_eq_nocase(key, "freq_uhz"))  div *= 1000000;
  else if(gs_eq_nocase(key, "ampl_v"))    mul = 1000;
  else if(gs_eq_nocase(key, "offs_v"))    mul = 1000;

  mant = mant * mul;
  *value = (mant + (div / 2)) / div;

  if(neg)
    *value = -*value;

  return(1);
}

//The menu value of an item (for the comparison)
static int64 gen_item_value(uint32 which)
{
  GENEXTSTATE *es = &gen_es[gen_ch];

  switch(which)
  {
    case GC_WAVE:   return((es->wave < gen_prof.nwaves) ? gen_prof.wavecode[es->wave] : 0);
    case GC_FREQ:   return(es->freq);
    case GC_AMPL:   return(es->ampl);
    case GC_OFFSET: return(es->offset);
    case GC_DUTY:   return(es->duty);
    case GC_PHASE:  return(es->phase);
  }

  return(0);
}

static void gen_item_set(uint32 which, int64 v)
{
  GENEXTSTATE *es = &gen_es[gen_ch];
  uint32 i;

  switch(which)
  {
    case GC_WAVE:
      for(i = 0; i < gen_prof.nwaves; i++)
        if(gen_prof.wavecode[i] == v)
          es->wave = i;
      break;

    case GC_FREQ:   es->freq   = (v < 0) ? 0 : (uint32)v; break;
    case GC_AMPL:   es->ampl   = (v < 0) ? 0 : (uint32)v; break;
    case GC_OFFSET: es->offset = (int32)v;                break;
    case GC_DUTY:   es->duty   = (v < 0) ? 0 : (uint32)v; break;
    case GC_PHASE:  es->phase  = (v < 0) ? 0 : (uint32)v; break;
  }
}

//Read one item: 1 when a value came, in *v
static uint32 gen_read_item(uint32 which, int64 *v)
{
  char ans[48];

  if(!gen_prof.rcmd[gen_ch][which][0])
    return(0);

  if(!gen_query(gen_prof.rcmd[gen_ch][which], ans, sizeof(ans)))
  {
    glog_begin();
    glog_s("READ ");
    glog_s(gen_prof.rcmd[gen_ch][which]);
    glog_s(": no answer");
    glog_end();
    return(0);
  }

  if(!gen_prof.rrep[gen_ch][which][0] || !gen_parse_reply(gen_prof.rrep[gen_ch][which], ans, v))
  {
    glog_begin();
    glog_s("READ ");
    glog_s(gen_prof.rcmd[gen_ch][which]);
    glog_s(": answer \"");
    glog_s(ans);
    glog_s("\" does not fit ");
    glog_s(gen_prof.rrep[gen_ch][which][0] ? gen_prof.rrep[gen_ch][which] : "(no read_..._reply)");
    glog_end();
    return(0);
  }

  return(1);
}

//After a setting: read back and compare
static void gen_check(uint32 which)
{
  int64 v, want = gen_item_value(which);

  if(!gen_read_item(which, &v))
    return;

  glog_begin();

  if(v == want)
  {
    gen_es[gen_ch].bad &= ~(1 << which);
    glog_s("CHECK OK ");
    glog_s(gen_prof.rcmd[gen_ch][which]);
    glog_s(" = ");
    glog_dec((int32)v);
  }
  else
  {
    gen_es[gen_ch].bad |= (1 << which);
    glog_s("MISMATCH ");
    glog_s(gen_prof.rcmd[gen_ch][which]);
    glog_s(": set ");
    glog_dec((int32)want);
    glog_s(", generator ");
    glog_dec((int32)v);
  }

  glog_end();
}

//All values the profile can read: into the menu (update) or only into the log
static void gen_read_all(uint32 update)
{
  uint32 c, any = 0;
  int64  v;

  for(c = GC_WAVE; c < GC_COUNT; c++)
  {
    if(!gen_prof.rcmd[gen_ch][c][0])
      continue;

    any = 1;

    if(gen_read_item(c, &v))
    {
      glog_begin();
      glog_s("READ ");
      glog_s(gen_prof.rcmd[gen_ch][c]);
      glog_s(" = ");
      glog_dec((int32)v);
      glog_s(update ? " (menu set)" : "");
      glog_end();

      if(update)
      {
        gen_item_set(c, v);
        gen_es[gen_ch].bad &= ~(1 << c);
      }
    }
  }

  if(!any)
    glog_line("READ: the profile has no read_ lines for this channel");
}

//Once after the link became ready: the menu takes the generator's values. 1 when it read now.
static uint32 gen_link_watch(void)
{
  static uint32 seen = 0;

  if(gen_link_state() == 1)
  {
    if(!seen && gen_uses_host())
    {
      seen = 1;
      glog_line("Link ready: reading the generator's values");
      gen_read_all(1);
      gen_panel_values_read();     //v1.01g7
      return(1);
    }
  }
  else
  {
    seen = 0;
  }

  return(0);
}

//v1.01g3: Diagnostics switch: the "> Log / Comm" row in the source list (saved in the settings, word 253), variable
//at the top

uint32 gen_log_menu_on(void)
{
  return(gen_log_menu);
}

void gen_log_menu_toggle(void)
{
  gen_log_menu ^= 1;
}

#if 0 //v1.01g5: the g4 side panel, replaced below (groups, memory 0/1/2 + user positions, measure switches)
//==============================================================================
//v1.01g4: side panel left of the generator menu (external generator only, always there, no Diagnostics switch).
//From the profile: [memory] (position < n >, Save, Load), [toggles], [buttons], [monitor] (live values every second),
//at the bottom the last answer / message.
//==============================================================================

#define GPN_ROW_H      30
#define GPN_BTN_H      26
#define GPN_MAX_HIT    32

enum { GPH_MEM_DOWN = 1, GPH_MEM_UP, GPH_MEM_SAVE, GPH_MEM_LOAD, GPH_TOGGLE, GPH_BUTTON };

typedef struct
{
  uint16 x, y, w, h;
  uint8  kind;
  uint8  index;
} GPNHIT;

static GPNHIT gpn_hit[GPN_MAX_HIT];
static uint32 gpn_nhit = 0;
static char   gpn_mon_val[GEN_MAX_MON][20];
static uint32 gpn_mon_time = 0;
static char   gpn_msg[40] = "";

static void gpn_add_hit(uint32 x, uint32 y, uint32 w, uint32 h, uint32 kind, uint32 index)
{
  if(gpn_nhit < GPN_MAX_HIT)
  {
    gpn_hit[gpn_nhit].x = x;
    gpn_hit[gpn_nhit].y = y;
    gpn_hit[gpn_nhit].w = w;
    gpn_hit[gpn_nhit].h = h;
    gpn_hit[gpn_nhit].kind = kind;
    gpn_hit[gpn_nhit].index = index;
    gpn_nhit++;
  }
}

//A button: grey, or orange when on
static void gpn_button(uint32 x, uint32 y, uint32 w, const char *text, uint32 on)
{
  display_set_fg_color(on ? ORANGE_COLOR : 0x00282828);
  display_fill_rounded_rect(x, y, w, GPN_BTN_H, 3);
  display_set_fg_color(on ? ORANGE_COLOR : GREY_COLOR);
  display_draw_rounded_rect(x, y, w, GPN_BTN_H, 3);
  display_set_font(&font_3);
  display_set_fg_color(on ? BLACK_COLOR : WHITE_COLOR);
  gen_text_cut(x + 6, y + 5, text, (w - 10) / 8);
}

static void gen_panel_draw_tmp(void)
{
  uint32 x = GPN_X, y, i;
  uint32 ybot = GPN_Y + GPN_H - 44;
  char   t[32];

  display_set_screen_buffer(displaybuffertmp);

  gpn_nhit = 0;

  //Internal generator: no panel, the screen under it
  if(!gen_ext)
  {
    display_set_source_buffer(displaybuffer1);
    display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);
    return;
  }

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(GPN_X, GPN_Y, GPN_W, GPN_H);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rect(GPN_X, GPN_Y, GPN_W, GPN_H);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(x + 8, GPN_Y + 6, "Functions");

  y = GPN_Y + 28;

  //Memory: position with < >, then Save / Load
  if(gen_prof.mem_count && (gen_prof.mem_save[0] || gen_prof.mem_load[0]) && ((y + (2 * GPN_ROW_H)) <= ybot))
  {
    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(x + 8, y + 5, "Mem");

    gpn_button(x + 44, y, 28, "<", 0);
    gpn_add_hit(x + 44, y, 28, GPN_BTN_H, GPH_MEM_DOWN, 0);

    gen_put_u(t, gen_mem_slot);
    gen_draw_box(x + 76, y + 2, 34, GREEN_COLOR);
    display_set_fg_color(WHITE_COLOR);
    display_text(x + 84, y + 5, (int8 *)t);

    gpn_button(x + 114, y, 28, ">", 0);
    gpn_add_hit(x + 114, y, 28, GPN_BTN_H, GPH_MEM_UP, 0);

    y += GPN_ROW_H;

    if(gen_prof.mem_save[0])
    {
      gpn_button(x + 6, y, 66, "Save", 0);
      gpn_add_hit(x + 6, y, 66, GPN_BTN_H, GPH_MEM_SAVE, 0);
    }

    if(gen_prof.mem_load[0])
    {
      gpn_button(x + 78, y, 66, "Load", 0);
      gpn_add_hit(x + 78, y, 66, GPN_BTN_H, GPH_MEM_LOAD, 0);
    }

    y += GPN_ROW_H + 4;
  }

  //Toggles: "Label: state"
  for(i = 0; (i < gen_prof.ntog) && ((y + GPN_ROW_H) <= ybot); i++)
  {
    gs_copy(t, gen_prof.tog_label[i], sizeof(t));
    gs_copy(t + gs_len(t), ": ", sizeof(t) - gs_len(t));
    gs_copy(t + gs_len(t), gen_tog_state[i] ? gen_prof.tog_ton[i] : gen_prof.tog_toff[i], sizeof(t) - gs_len(t));

    gpn_button(x + 6, y, GPN_W - 12, t, gen_tog_state[i]);
    gpn_add_hit(x + 6, y, GPN_W - 12, GPN_BTN_H, GPH_TOGGLE, i);
    y += GPN_ROW_H;
  }

  //Buttons
  for(i = 0; (i < gen_prof.nbtn) && ((y + GPN_ROW_H) <= ybot); i++)
  {
    gpn_button(x + 6, y, GPN_W - 12, gen_prof.btn_label[i], 0);
    gpn_add_hit(x + 6, y, GPN_W - 12, GPN_BTN_H, GPH_BUTTON, i);
    y += GPN_ROW_H;
  }

  //Live values
  if(gen_prof.nmon)
    y += 4;

  for(i = 0; (i < gen_prof.nmon) && ((y + 18) <= ybot); i++)
  {
    display_set_font(&font_2);
    display_set_fg_color(LIGHTGREY_COLOR);
    display_set_fg_color(0x00A0A0A0);
    display_text(x + 8, y, (int8 *)gen_prof.mon_label[i]);
    display_set_fg_color(gen_link_ok() ? GREEN_COLOR : 0x00808080);
    display_text(x + 8, y + 13, (int8 *)(gpn_mon_val[i][0] ? gpn_mon_val[i] : "-"));
    y += 30;
  }

  //The last message / answer, two lines of 17 characters
  display_set_font(&font_0);
  display_set_fg_color(YELLOW_COLOR);

  {
    char l1[18], l2[18];
    uint32 n = gs_len(gpn_msg);

    gs_copy(l1, gpn_msg, sizeof(l1));
    gs_copy(l2, (n > 17) ? &gpn_msg[17] : "", sizeof(l2));
    display_text(x + 6, GPN_Y + GPN_H - 38, (int8 *)l1);
    display_text(x + 6, GPN_Y + GPN_H - 20, (int8 *)l2);
  }
}

static void gen_panel_redraw(void)
{
  gen_panel_draw_tmp();

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);
}

//The answer of the last command for the panel's message line (last log line without the time)
static void gpn_msg_from_log(const char *prefix)
{
  gs_copy(gpn_msg, prefix, sizeof(gpn_msg));

  if(glog_count)
  {
    const char *l = glog_ring[(glog_head + GLOG_LINES - 1) % GLOG_LINES];

    if(gs_prefix_nocase(&l[GLOG_TIME_W], "RX ", 3))
    {
      //"RX n: text |hex": only the text
      const char *q = &l[GLOG_TIME_W];
      char   ans[24];
      uint32 k = 0;

      while(*q && (*q != ':'))
        q++;

      if(*q == ':')
        q += 2;

      while(*q && (*q != '|') && (k < (sizeof(ans) - 1)))
        ans[k++] = *q++;

      ans[k] = 0;
      gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
      gs_copy(gpn_msg + gs_len(gpn_msg), ans, sizeof(gpn_msg) - gs_len(gpn_msg));
    }
  }
}

//A command of the panel: the template formatted ({n} = memory position), sent, the answer logged
static void gpn_send(const char *tpl)
{
  char line[GEN_CMD_LEN + 16];

  gen_format(line, sizeof(line), tpl);

  if(gen_prof.max_len && ((gs_len(line) + gs_len(gen_prof.eol)) > gen_prof.max_len))
  {
    glog_begin();
    glog_s("NOT SENT, longer than max_len: ");
    glog_s(line);
    glog_end();
    return;
  }

  gen_send_text(line);
}

static uint32 gen_panel_touch(void)
{
  uint32 i;

  for(i = 0; i < gpn_nhit; i++)
  {
    GPNHIT *h = &gpn_hit[i];

    if((xtouch < h->x) || (xtouch > (h->x + h->w)) || (ytouch < h->y) || (ytouch > (h->y + h->h)))
      continue;

    //Pressed look
    display_set_screen_buffer((uint16 *)maindisplaybuffer);
    display_set_fg_color(ORANGE_COLOR);
    display_draw_rounded_rect(h->x, h->y, h->w, h->h, 3);
    tp_i2c_wait_for_touch_release();

    if(!gen_link_ok() && (h->kind != GPH_MEM_DOWN) && (h->kind != GPH_MEM_UP))
    {
      gs_copy(gpn_msg, "Generator not ready", sizeof(gpn_msg));
      gen_panel_redraw();
      return(1);
    }

    switch(h->kind)
    {
      case GPH_MEM_DOWN:
        gen_mem_slot = gen_mem_slot ? (gen_mem_slot - 1) : (gen_prof.mem_count - 1);
        break;

      case GPH_MEM_UP:
        gen_mem_slot = ((gen_mem_slot + 1) < gen_prof.mem_count) ? (gen_mem_slot + 1) : 0;
        break;

      case GPH_MEM_SAVE:
      {
        char t[24];

        glog_begin();
        glog_s("Panel: save to memory ");
        glog_dec(gen_mem_slot);
        glog_end();
        gpn_send(gen_prof.mem_save);

        gs_copy(t, "Saved to ", sizeof(t));
        gen_put_u(t + gs_len(t), gen_mem_slot);
        gs_copy(gpn_msg, t, sizeof(gpn_msg));
        break;
      }

      case GPH_MEM_LOAD:
      {
        char t[24];

        glog_begin();
        glog_s("Panel: load memory ");
        glog_dec(gen_mem_slot);
        glog_end();
        gpn_send(gen_prof.mem_load);

        //The generator has other values now: read what the profile can, the menu takes them
        gen_read_all(1);
        gen_menu_redraw();
        scope_generator_settings(0);

        gs_copy(t, "Loaded ", sizeof(t));
        gen_put_u(t + gs_len(t), gen_mem_slot);
        gs_copy(gpn_msg, t, sizeof(gpn_msg));
        break;
      }

      case GPH_TOGGLE:
      {
        uint32 k = h->index;
        const char *cmd;

        gen_tog_state[k] ^= 1;
        cmd = gen_tog_state[k] ? gen_prof.tog_on[k] : gen_prof.tog_off[k];

        glog_begin();
        glog_s("Panel: ");
        glog_s(gen_prof.tog_label[k]);
        glog_s(" ");
        glog_s(gen_tog_state[k] ? gen_prof.tog_ton[k] : gen_prof.tog_toff[k]);
        glog_end();

        if(cmd[0])
          gpn_send(cmd);

        gs_copy(gpn_msg, gen_prof.tog_label[k], sizeof(gpn_msg));
        gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
        gs_copy(gpn_msg + gs_len(gpn_msg), gen_tog_state[k] ? gen_prof.tog_ton[k] : gen_prof.tog_toff[k], sizeof(gpn_msg) - gs_len(gpn_msg));
        break;
      }

      case GPH_BUTTON:
        glog_begin();
        glog_s("Panel: ");
        glog_s(gen_prof.btn_label[h->index]);
        glog_end();
        gpn_send(gen_prof.btn_cmd[h->index]);
        gpn_msg_from_log(gen_prof.btn_label[h->index]);
        break;
    }

    gen_panel_redraw();
    return(1);
  }

  return(0);
}

//Live values: every second while the menu is open (host and link ready only)
static void gen_panel_tick(void)
{
  uint32 i, changed = 0;

  if(!gen_ext || !gen_prof.nmon || !gen_uses_host() || !gen_link_ok())
    return;

  if((timer0_get_ticks() - gpn_mon_time) < 1000)
    return;

  gpn_mon_time = timer0_get_ticks();

  for(i = 0; i < gen_prof.nmon; i++)
  {
    char   ans[48];
    int64  v;
    char   t[20];
    const char *form = gen_prof.mon_rep[i];
    const char *k;

    if(!gen_prof.mon_cmd[i][0])
      continue;

    if(!gen_query(gen_prof.mon_cmd[i], ans, sizeof(ans)))
    {
      gs_copy(t, "no answer", sizeof(t));
    }
    else if(!form[0] || !gen_parse_reply(form, ans, &v))
    {
      //No form or it does not fit: the answer as it is
      gs_copy(t, ans, sizeof(t));
    }
    else
    {
      //Shown in the unit of the form's key
      for(k = form; *k && (*k != '{'); k++)
        ;

      if(*k == '{')
        k++;

      if(gs_prefix_nocase(k, "freq", 4))
      {
        make_freq_to_long_text(t, (v < 0) ? 0 : (uint32)v);
      }
      else if(gs_prefix_nocase(k, "ampl", 4) || gs_prefix_nocase(k, "offs", 4))
      {
        t[0] = '-';
        make_volt_to_long_text((v < 0) ? &t[1] : t, (uint32)((v < 0) ? -v : v));
      }
      else
      {
        if(v < 0)
        {
          t[0] = '-';
          gen_put_u(&t[1], (uint32)(-v));
        }
        else
        {
          gen_put_u(t, (uint32)v);
        }
      }
    }

    if(!gs_eq_nocase(t, gpn_mon_val[i]))
    {
      gs_copy(gpn_mon_val[i], t, sizeof(gpn_mon_val[i]));
      changed = 1;
    }
  }

  if(changed)
    gen_panel_redraw();
}

#endif

#if 0 //v1.01g6: the g5 side panel (one column), changed copy below
//==============================================================================
//v1.01g5: side panel left of the generator menu (external generator only), 200 px wide, down to the bottom of the
//trace area, in coloured groups:
//  Memory ([memory]): special positions (special=0:Power ON|1:Sweep begin|2:Sweep end) each with Save / Load, a grid
//                     of the user positions (user_from .. count - 1) with Save n / Load n of the chosen one
//  [group Name]:      toggles (2 per row, filled = on), buttons (2 per row), monitors (label, switch, value; read every
//                     second while on; exclusive=1: one on at a time; monitor_off= sent when the last one goes off and
//                     when the menu closes, e.g. bw{wave} brings a FY2200S back from the counter to the generator)
//  bottom:            the last message / answer
//==============================================================================

#define GPN_BTN_H      24
#define GPN_GAP        4
#define GPN_MAX_HIT    48

enum { GPH_SPEC_SAVE = 1, GPH_SPEC_LOAD, GPH_CELL, GPH_USER_SAVE, GPH_USER_LOAD, GPH_ITEM };

static GHIT   gpn_hit[GPN_MAX_HIT];
static uint32 gpn_nhit = 0;
static uint8  gpn_on[GEN_MAX_ITEMS];
static char   gpn_val[GEN_MAX_ITEMS][20];
static uint32 gpn_mon_time = 0;
static char   gpn_msg[48] = "";
static uint32 gpn_user = 0xFFFF;       //chosen user position (0xFFFF = the first one)

#define GPN_MEM_COLOR   0x003C8CFF

static void gpn_add(uint32 x, uint32 y, uint32 w, uint32 h, uint32 kind, uint32 index)
{
  if(gpn_nhit < GPN_MAX_HIT)
  {
    gpn_hit[gpn_nhit].x = x;
    gpn_hit[gpn_nhit].y = y;
    gpn_hit[gpn_nhit].w = w;
    gpn_hit[gpn_nhit].h = h;
    gpn_hit[gpn_nhit].kind = kind;
    gpn_hit[gpn_nhit].index = index;
    gpn_nhit++;
  }
}

//Group frame with its title in the group's colour
static void gpn_frame(uint32 y, uint32 h, const char *title, uint32 color)
{
  display_set_fg_color(color);
  display_draw_rounded_rect(GPN_X + 3, y, GPN_W - 6, h, 4);
  display_set_font(&font_3);
  display_text(GPN_X + 10, y + 2, (int8 *)title);
}

//A darker shade of a colour (button fill)
static uint32 gpn_dark(uint32 c)
{
  return(((c >> 2) & 0x003F3F3F));
}

static void gpn_btn(uint32 x, uint32 y, uint32 w, const char *text, uint32 color, uint32 on, PFONTDATA font)
{
  gs_button(x, y, w, GPN_BTN_H, text, on ? color : gpn_dark(color), on ? color : (color & 0x00C0C0C0), on ? BLACK_COLOR : WHITE_COLOR, font);
}

static uint32 gpn_user_pos(void)
{
  if((gpn_user == 0xFFFF) || (gpn_user < gen_prof.mem_user_from) || (gpn_user >= gen_prof.mem_count))
    gpn_user = gen_prof.mem_user_from;

  return(gpn_user);
}

//Height of a group's items (for the frame): toggles and buttons 2 per row, monitors 2 rows each
static uint32 gpn_group_h(uint32 g)
{
  uint32 i, h = 0, half = 0;

  for(i = 0; i < gen_prof.nitem; i++)
  {
    GENITEM *it = &gen_prof.item[i];

    if(it->group != g)
      continue;

    if(it->kind == GIT_MONITOR)
    {
      if(half)
      {
        h += GPN_BTN_H + GPN_GAP;
        half = 0;
      }

      h += 16 + GPN_BTN_H + GPN_GAP;
    }
    else
    {
      if(!half)
        half = 1;
      else
      {
        h += GPN_BTN_H + GPN_GAP;
        half = 0;
      }
    }
  }

  if(half)
    h += GPN_BTN_H + GPN_GAP;

  return(h);
}

static void gen_panel_draw_tmp(void)
{
  uint32 x = GPN_X, y, i, g;
  uint32 ybot = GPN_Y + GPN_H - 18;
  char   t[32];

  display_set_screen_buffer(displaybuffertmp);

  gpn_nhit = 0;

  //Internal generator: no panel, the screen under it
  if(!gen_ext)
  {
    display_set_source_buffer(displaybuffer1);
    display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);
    return;
  }

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(GPN_X, GPN_Y, GPN_W, GPN_H);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rect(GPN_X, GPN_Y, GPN_W, GPN_H);

  y = GPN_Y + 4;

  //Memory
  if(gen_prof.mem_count && (gen_prof.mem_save[0] || gen_prof.mem_load[0]))
  {
    uint32 nuser = (gen_prof.mem_count > gen_prof.mem_user_from) ? (gen_prof.mem_count - gen_prof.mem_user_from) : 0;
    uint32 rows  = (nuser + 5) / 6;
    uint32 h     = 20 + (gen_prof.mem_nspec * (GPN_BTN_H + 1)) + (rows * 22) + (nuser ? (GPN_BTN_H + 6) : 0) + 4;
    uint32 sel   = gpn_user_pos();

    gpn_frame(y, h, "Memory", GPN_MEM_COLOR);
    y += 20;

    //Special positions: label, Save, Load
    for(i = 0; i < gen_prof.mem_nspec; i++)
    {
      display_set_font(&font_3);
      display_set_fg_color(WHITE_COLOR);
      display_text(x + 10, y + 4, (int8 *)gen_prof.mem_spec_label[i]);

      if(gen_prof.mem_save[0])
      {
        gpn_btn(x + 104, y, 44, "Save", GPN_MEM_COLOR, 0, &font_3);
        gpn_add(x + 104, y, 44, GPN_BTN_H, GPH_SPEC_SAVE, i);
      }

      if(gen_prof.mem_load[0])
      {
        gpn_btn(x + 151, y, 44, "Load", GPN_MEM_COLOR, 0, &font_3);
        gpn_add(x + 151, y, 44, GPN_BTN_H, GPH_SPEC_LOAD, i);
      }

      y += GPN_BTN_H + 1;
    }

    //User positions: 6 per row, the chosen one filled
    for(i = 0; i < nuser; i++)
    {
      uint32 n  = gen_prof.mem_user_from + i;
      uint32 cx = x + 8 + ((i % 6) * 31);
      uint32 cy = y + 2 + ((i / 6) * 22);

      gen_put_u(t, n);
      gs_button(cx, cy, 28, 20, t, (n == sel) ? GPN_MEM_COLOR : 0x00283048, (n == sel) ? GPN_MEM_COLOR : 0x00405070,
                (n == sel) ? BLACK_COLOR : WHITE_COLOR, &font_2);
      gpn_add(cx, cy, 28, 20, GPH_CELL, n);
    }

    y += rows * 22;

    //Save n / Load n of the chosen user position
    if(nuser)
    {
      y += 4;

      gs_copy(t, "Save ", sizeof(t));
      gen_put_u(t + gs_len(t), sel);

      if(gen_prof.mem_save[0])
      {
        gpn_btn(x + 8, y, 90, t, GPN_MEM_COLOR, 0, &font_3);
        gpn_add(x + 8, y, 90, GPN_BTN_H, GPH_USER_SAVE, 0);
      }

      gs_copy(t, "Load ", sizeof(t));
      gen_put_u(t + gs_len(t), sel);

      if(gen_prof.mem_load[0])
      {
        gpn_btn(x + 102, y, 90, t, GPN_MEM_COLOR, 0, &font_3);
        gpn_add(x + 102, y, 90, GPN_BTN_H, GPH_USER_LOAD, 0);
      }

      y += GPN_BTN_H + 2;
    }

    y += 8;
  }

  //Groups
  for(g = 0; g < gen_prof.ngroup; g++)
  {
    uint32 c = gen_prof.grp_color[g];
    uint32 h = 20 + gpn_group_h(g) + 2;
    uint32 half = 0;

    if((y + h) > ybot)
      break;

    gpn_frame(y, h, gen_prof.grp_name[g], c);
    y += 20;

    for(i = 0; i < gen_prof.nitem; i++)
    {
      GENITEM *it = &gen_prof.item[i];

      if(it->group != g)
        continue;

      if(it->kind == GIT_MONITOR)
      {
        if(half)
        {
          y += GPN_BTN_H + GPN_GAP;
          half = 0;
        }

        //Label, then the switch and the value
        display_set_font(&font_3);
        display_set_fg_color(WHITE_COLOR);
        display_text(x + 10, y, (int8 *)it->label);
        y += 16;

        if(it->sw)
        {
          gpn_btn(x + 8, y, 50, gpn_on[i] ? "ON" : "OFF", c, gpn_on[i], &font_3);
          gpn_add(x + 8, y, 50, GPN_BTN_H, GPH_ITEM, i);
        }

        display_set_font(&font_4);
        display_set_fg_color((gpn_on[i] || !it->sw) ? GREEN_COLOR : 0x00707070);
        display_text(x + (it->sw ? 66 : 10), y + 4, (int8 *)((gpn_on[i] || !it->sw) ? (gpn_val[i][0] ? gpn_val[i] : "-") : "off"));

        y += GPN_BTN_H + GPN_GAP;
      }
      else
      {
        uint32 bx = x + (half ? 102 : 8);

        if(it->kind == GIT_TOGGLE)
        {
          gs_copy(t, it->label, sizeof(t));
          gs_copy(t + gs_len(t), " ", sizeof(t) - gs_len(t));
          gs_copy(t + gs_len(t), gpn_on[i] ? it->ton : it->toff, sizeof(t) - gs_len(t));
          gpn_btn(bx, y, 90, t, c, gpn_on[i], &font_3);
        }
        else
        {
          gpn_btn(bx, y, 90, it->label, c, 0, &font_3);
        }

        gpn_add(bx, y, 90, GPN_BTN_H, GPH_ITEM, i);

        if(half)
        {
          y += GPN_BTN_H + GPN_GAP;
          half = 0;
        }
        else
        {
          half = 1;
        }
      }
    }

    if(half)
      y += GPN_BTN_H + GPN_GAP;

    y += 8;
  }

  //The last message / answer
  display_set_font(&font_0);
  display_set_fg_color(YELLOW_COLOR);

  {
    char l1[25];

    gs_copy(l1, gpn_msg, sizeof(l1));
    display_text(x + 6, GPN_Y + GPN_H - 19, (int8 *)l1);
  }
}

static void gen_panel_redraw(void)
{
  gen_panel_draw_tmp();

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);
}

//The answer of the last command for the message line (text part of the last RX log line)
static void gpn_msg_from_log(const char *prefix)
{
  gs_copy(gpn_msg, prefix, sizeof(gpn_msg));

  if(glog_count)
  {
    const char *l = glog_ring[(glog_head + GLOG_LINES - 1) % GLOG_LINES];

    if(gs_prefix_nocase(&l[GLOG_TIME_W], "RX ", 3))
    {
      const char *q = &l[GLOG_TIME_W];
      char   ans[24];
      uint32 k = 0;

      while(*q && (*q != ':'))
        q++;

      if(*q == ':')
        q += 2;

      while(*q && (*q != '|') && (k < (sizeof(ans) - 1)))
        ans[k++] = *q++;

      ans[k] = 0;
      gs_copy(gpn_msg + gs_len(gpn_msg), ": ", sizeof(gpn_msg) - gs_len(gpn_msg));
      gs_copy(gpn_msg + gs_len(gpn_msg), ans, sizeof(gpn_msg) - gs_len(gpn_msg));
    }
  }
}

//A command of the panel: the template formatted ({n} = memory position), max_len checked, sent, the answer logged
static void gpn_send(const char *tpl, uint32 n)
{
  char line[GEN_CMD_LEN + 16];

  gen_mem_slot = n;
  gen_format(line, sizeof(line), tpl);

  if(gen_prof.max_len && ((gs_len(line) + gs_len(gen_prof.eol)) > gen_prof.max_len))
  {
    glog_begin();
    glog_s("NOT SENT, longer than max_len: ");
    glog_s(line);
    glog_end();
    return;
  }

  gen_send_text(line);
}

//Measure switches of a group: off (and the group's monitor_off sent once when one was on)
static void gpn_monitors_off(uint32 g, uint32 except, uint32 send)
{
  uint32 i, was = 0;

  for(i = 0; i < gen_prof.nitem; i++)
  {
    GENITEM *it = &gen_prof.item[i];

    if((it->group == g) && (it->kind == GIT_MONITOR) && it->sw && gpn_on[i] && (i != except))
    {
      gpn_on[i] = 0;
      was = 1;
    }
  }

  if(was && send && gen_prof.grp_off[g][0])
  {
    glog_begin();
    glog_s("Panel: measuring off, ");
    glog_s(gen_prof.grp_off[g]);
    glog_end();

    //Several commands separated by ';'
    {
      char   c[GEN_CMD_LEN];
      const char *p = gen_prof.grp_off[g];

      while(*p)
      {
        uint32 k = 0;

        while(*p && (*p != ';') && (k < (sizeof(c) - 1)))
          c[k++] = *p++;

        c[k] = 0;

        if(c[0])
          gpn_send(c, gen_mem_slot);

        if(*p == ';')
          p++;
      }
    }
  }
}

//The menu closes: all measuring off, the generator back to its normal mode
static void gen_panel_close(void)
{
  uint32 g;

  if(!gen_ext || !gen_link_ok())
  {
    for(g = 0; g < GEN_MAX_ITEMS; g++)
      gpn_on[g] = (g < gen_prof.nitem) && (gen_prof.item[g].kind == GIT_TOGGLE) ? gpn_on[g] : 0;

    return;
  }

  for(g = 0; g < gen_prof.ngroup; g++)
    gpn_monitors_off(g, 0xFF, 1);
}

static uint32 gen_panel_touch(void)
{
  uint32 i;

  for(i = 0; i < gpn_nhit; i++)
  {
    GHIT  *h = &gpn_hit[i];
    char   t[40];

    if((xtouch < h->x) || (xtouch > (h->x + h->w)) || (ytouch < h->y) || (ytouch > (h->y + h->h)))
      continue;

    //Pressed look
    display_set_screen_buffer((uint16 *)maindisplaybuffer);
    display_set_fg_color(WHITE_COLOR);
    display_draw_rounded_rect(h->x, h->y, h->w, h->h, 3);
    tp_i2c_wait_for_touch_release();

    if(h->kind == GPH_CELL)
    {
      gpn_user = h->index;
      gen_panel_redraw();
      return(1);
    }

    if(!gen_link_ok())
    {
      gs_copy(gpn_msg, "Generator not ready", sizeof(gpn_msg));
      gen_panel_redraw();
      return(1);
    }

    switch(h->kind)
    {
      case GPH_SPEC_SAVE:
      case GPH_USER_SAVE:
      {
        uint32 n = (h->kind == GPH_SPEC_SAVE) ? gen_prof.mem_spec_n[h->index] : gpn_user_pos();

        glog_begin();
        glog_s("Panel: save to memory ");
        glog_dec(n);
        glog_end();
        gpn_send(gen_prof.mem_save, n);

        gs_copy(t, "Saved to ", sizeof(t));
        gs_copy(t + gs_len(t), (h->kind == GPH_SPEC_SAVE) ? gen_prof.mem_spec_label[h->index] : "", sizeof(t) - gs_len(t));
        gs_copy(t + gs_len(t), " ", sizeof(t) - gs_len(t));
        gen_put_u(t + gs_len(t), n);
        gs_copy(gpn_msg, t, sizeof(gpn_msg));
        break;
      }

      case GPH_SPEC_LOAD:
      case GPH_USER_LOAD:
      {
        uint32 n = (h->kind == GPH_SPEC_LOAD) ? gen_prof.mem_spec_n[h->index] : gpn_user_pos();

        glog_begin();
        glog_s("Panel: load memory ");
        glog_dec(n);
        glog_end();
        gpn_send(gen_prof.mem_load, n);

        //The generator has other values now: read what the profile can, the menu takes them
        gen_read_all(1);
        gen_menu_redraw();
        scope_generator_settings(0);

        gs_copy(t, "Loaded ", sizeof(t));
        gs_copy(t + gs_len(t), (h->kind == GPH_SPEC_LOAD) ? gen_prof.mem_spec_label[h->index] : "", sizeof(t) - gs_len(t));
        gs_copy(t + gs_len(t), " ", sizeof(t) - gs_len(t));
        gen_put_u(t + gs_len(t), n);
        gs_copy(gpn_msg, t, sizeof(gpn_msg));
        break;
      }

      case GPH_ITEM:
      {
        uint32   k = h->index;
        GENITEM *it = &gen_prof.item[k];

        if(it->kind == GIT_TOGGLE)
        {
          gpn_on[k] ^= 1;

          glog_begin();
          glog_s("Panel: ");
          glog_s(it->label);
          glog_s(" ");
          glog_s(gpn_on[k] ? it->ton : it->toff);
          glog_end();

          if(gpn_on[k] ? it->a[0] : it->b[0])
            gpn_send(gpn_on[k] ? it->a : it->b, gen_mem_slot);

          gs_copy(gpn_msg, it->label, sizeof(gpn_msg));
          gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
          gs_copy(gpn_msg + gs_len(gpn_msg), gpn_on[k] ? it->ton : it->toff, sizeof(gpn_msg) - gs_len(gpn_msg));
        }
        else if(it->kind == GIT_BUTTON)
        {
          glog_begin();
          glog_s("Panel: ");
          glog_s(it->label);
          glog_end();
          gpn_send(it->a, gen_mem_slot);
          gpn_msg_from_log(it->label);
        }
        else if(it->sw)
        {
          //Measure switch: on = the others of an exclusive group off (no command, the new one switches the mode)
          if(!gpn_on[k])
          {
            if(gen_prof.grp_excl[it->group])
              gpn_monitors_off(it->group, k, 0);

            gpn_on[k] = 1;
            gpn_val[k][0] = 0;
            gpn_mon_time = 0;     //read at once

            glog_begin();
            glog_s("Panel: ");
            glog_s(it->label);
            glog_s(" on");
            glog_end();

            gs_copy(gpn_msg, it->label, sizeof(gpn_msg));
            gs_copy(gpn_msg + gs_len(gpn_msg), " on", sizeof(gpn_msg) - gs_len(gpn_msg));
          }
          else
          {
            uint32 j, other = 0;

            gpn_on[k] = 0;

            for(j = 0; j < gen_prof.nitem; j++)
              if((gen_prof.item[j].group == it->group) && (gen_prof.item[j].kind == GIT_MONITOR) && gen_prof.item[j].sw && gpn_on[j])
                other = 1;

            //The last one off: back to the generator mode
            if(!other)
            {
              gpn_on[k] = 1;
              gpn_monitors_off(it->group, 0xFF, 1);
            }

            gs_copy(gpn_msg, it->label, sizeof(gpn_msg));
            gs_copy(gpn_msg + gs_len(gpn_msg), " off", sizeof(gpn_msg) - gs_len(gpn_msg));
          }
        }
        break;
      }
    }

    gen_panel_redraw();
    return(1);
  }

  return(0);
}

//Live values: every second while the menu is open (switched on ones, or those without a switch)
static void gen_panel_tick(void)
{
  uint32 i, changed = 0, any = 0;

  if(!gen_ext || !gen_uses_host() || !gen_link_ok())
    return;

  for(i = 0; i < gen_prof.nitem; i++)
    if((gen_prof.item[i].kind == GIT_MONITOR) && (gpn_on[i] || !gen_prof.item[i].sw))
      any = 1;

  if(!any || ((timer0_get_ticks() - gpn_mon_time) < 1000))
    return;

  gpn_mon_time = timer0_get_ticks();

  for(i = 0; i < gen_prof.nitem; i++)
  {
    GENITEM    *it = &gen_prof.item[i];
    char        ans[48];
    int64       v;
    char        t[20];
    const char *k;

    if((it->kind != GIT_MONITOR) || !it->a[0] || (it->sw && !gpn_on[i]))
      continue;

    if(!gen_query(it->a, ans, sizeof(ans)))
    {
      gs_copy(t, "no answer", sizeof(t));
    }
    else if(!it->b[0] || !gen_parse_reply(it->b, ans, &v))
    {
      gs_copy(t, ans, sizeof(t));
    }
    else
    {
      for(k = it->b; *k && (*k != '{'); k++)
        ;

      if(*k == '{')
        k++;

      if(gs_prefix_nocase(k, "freq", 4))
      {
        make_freq_to_long_text(t, (v < 0) ? 0 : (uint32)v);
      }
      else if(gs_prefix_nocase(k, "ampl", 4) || gs_prefix_nocase(k, "offs", 4))
      {
        t[0] = '-';
        make_volt_to_long_text((v < 0) ? &t[1] : t, (uint32)((v < 0) ? -v : v));
      }
      else if(v < 0)
      {
        t[0] = '-';
        gen_put_u(&t[1], (uint32)(-v));
      }
      else
      {
        gen_put_u(t, (uint32)v);
      }
    }

    if(!gs_eq_nocase(t, gpn_val[i]))
    {
      gs_copy(gpn_val[i], t, sizeof(gpn_val[i]));
      changed = 1;
    }
  }

  if(changed)
    gen_panel_redraw();
}
#endif

//==============================================================================
//v1.01g6: (copy of g5, changed) two columns: Memory on the left, the groups on the right. g5 text:
//v1.01g5: side panel left of the generator menu (external generator only), 200 px wide, down to the bottom of the
//trace area, in coloured groups:
//  Memory ([memory]): special positions (special=0:Power ON|1:Sweep begin|2:Sweep end) each with Save / Load, a grid
//                     of the user positions (user_from .. count - 1) with Save n / Load n of the chosen one
//  [group Name]:      toggles (2 per row, filled = on), buttons (2 per row), monitors (label, switch, value; read every
//                     second while on; exclusive=1: one on at a time; monitor_off= sent when the last one goes off and
//                     when the menu closes, e.g. bw{wave} brings a FY2200S back from the counter to the generator)
//  bottom:            the last message / answer
//==============================================================================

#define GPN_BTN_H      24
#define GPN_GAP        4
#define GPN_MAX_HIT    56
#if 0 //v1.01h1: wider columns
#define GPN_LX         (GPN_X + 3)          //v1.01g6: left column (Memory)
#define GPN_LW         148
#define GPN_RX         (GPN_X + 154)        //v1.01g6: right column (groups)
#define GPN_RW         196
#endif
#define GPN_LX         (GPN_X + 3)          //v1.01h1: left column (Memory) 190 px
#define GPN_LW         190
#define GPN_RX         (GPN_X + 197)        //v1.01h1: right column (groups) 220 px
#define GPN_RW         220
#define GPN_MB_H       28                   //v1.01h1: memory buttons and the name box
#define GPN_HALF_W     ((GPN_RW - 18) / 2)  //v1.01h1: a half row button of a group
#define GPN_MON_LBL_H  24                   //v1.01h4: label of a monitor to its switch / value (was 16)

#if 0 //v1.01h2: GPH_NAME
enum { GPH_SPEC_SAVE = 1, GPH_SPEC_LOAD, GPH_CELL, GPH_USER_SAVE, GPH_USER_LOAD, GPH_ITEM, GPH_SPEC_SET, GPH_VAL_DN, GPH_VAL_UP, GPH_STATUS };   //v1.01g7: value < >, status
#endif
enum { GPH_SPEC_SAVE = 1, GPH_SPEC_LOAD, GPH_CELL, GPH_USER_SAVE, GPH_USER_LOAD, GPH_ITEM, GPH_SPEC_SET, GPH_VAL_DN, GPH_VAL_UP, GPH_STATUS, GPH_NAME };   //v1.01h2: GPH_NAME = the name box

static GHIT   gpn_hit[GPN_MAX_HIT];
static uint32 gpn_nhit = 0;
static uint8  gpn_on[GEN_MAX_ITEMS];
static char   gpn_val[GEN_MAX_ITEMS][20];
static uint32 gpn_mon_time = 0;
#if 0 //v1.01h2: 50 characters in the status line
static char   gpn_msg[48] = "";
#endif
static char   gpn_msg[64] = "";     //v1.01h2
static uint32 gpn_user = 0xFFFF;       //chosen user position (0xFFFF = the first one)

#define GPN_MEM_COLOR   0x003C8CFF

static void gpn_add(uint32 x, uint32 y, uint32 w, uint32 h, uint32 kind, uint32 index)
{
  if(gpn_nhit < GPN_MAX_HIT)
  {
    gpn_hit[gpn_nhit].x = x;
    gpn_hit[gpn_nhit].y = y;
    gpn_hit[gpn_nhit].w = w;
    gpn_hit[gpn_nhit].h = h;
    gpn_hit[gpn_nhit].kind = kind;
    gpn_hit[gpn_nhit].index = index;
    gpn_nhit++;
  }
}

//Group frame with its title in the group's colour
static void gpn_frame(uint32 x, uint32 w, uint32 y, uint32 h, const char *title, uint32 color)
{
  display_set_fg_color(color);
  display_draw_rounded_rect(x, y, w, h, 4);
  display_set_font(&font_3);
  display_text(x + 7, y + 2, (int8 *)title);
}

//v1.01g6: colours of the special positions (Power ON yellow, Sweep begin green, Sweep end cyan)
static uint32 gpn_spec_color(uint32 i)
{
  static const uint32 col[GEN_MAX_SPEC] = { 0x00F0D000, 0x0040D040, 0x0000C8D8, 0x00D070D0 };

  return(col[i % GEN_MAX_SPEC]);
}

//v1.01g6: Save (red edge) / Load (green edge) / Set (cyan edge) buttons
static void gpn_act(uint32 x, uint32 y, uint32 w, uint32 h, const char *text, uint32 edge, PFONTDATA font)
{
  gs_button(x, y, w, h, text, 0x00282828, edge, WHITE_COLOR, font);
}

#define GPN_SAVE_EDGE  0x00E03030
#define GPN_LOAD_EDGE  0x0030D030
#define GPN_SET_EDGE   0x0000B0D0

//A darker shade of a colour (button fill)
static uint32 gpn_dark(uint32 c)
{
  return(((c >> 2) & 0x003F3F3F));
}

static void gpn_btn(uint32 x, uint32 y, uint32 w, const char *text, uint32 color, uint32 on, PFONTDATA font)
{
  gs_button(x, y, w, GPN_BTN_H, text, on ? color : gpn_dark(color), on ? color : (color & 0x00C0C0C0), on ? BLACK_COLOR : WHITE_COLOR, font);
}

static uint32 gpn_user_pos(void)
{
  if((gpn_user == 0xFFFF) || (gpn_user < gen_prof.mem_user_from) || (gpn_user >= gen_prof.mem_count))
    gpn_user = gen_prof.mem_user_from;

  return(gpn_user);
}

//v1.01g6: name of a memory position ("" = none)
static const char *gen_mem_name(uint32 n)
{
  return((n < GEN_MAX_MEM) ? gen_prof.mem_name[n] : "");
}

//v1.01g6: position in set_for= (a Set button) / in confirm= (Save asks first)
static uint32 gen_mem_in_list(const char *list, uint32 n)
{
  while(*list)
  {
    if(((*list >= '0') && (*list <= '9')) && (gs_atou(list) == n))
      return(1);

    while((*list >= '0') && (*list <= '9'))
      list++;

    while(*list && ((*list < '0') || (*list > '9')))
      list++;
  }

  return(0);
}

#if 0 //v1.01h1: no Set buttons any more (sweep values in the Sweep group)
static uint32 gen_mem_is_set(uint32 n)
{
  return(gen_mem_in_list(gen_prof.mem_set_for, n));
}
#endif

static uint32 gen_mem_confirm(uint32 n)
{
  return(gen_mem_in_list(gen_prof.mem_confirm, n));
}

#if 0 //v1.01h2: an empty name deletes it (opened by a tap on the name box)
//v1.01g6: name of a position with the text keyboard (full screen, the screen kept in displaybuffer4), written into
//the profile ([memory] name<n>=) and kept in RAM
static void gpn_name_edit(uint32 n)
{
  char   t[GEN_MEM_NAME];
  char   title[48];
  char   key[12];

  if(n >= GEN_MAX_MEM)
    return;

  gs_copy(t, gen_prof.mem_name[n], sizeof(t));
  gs_copy(title, "Name of memory position ", sizeof(title));
  gen_put_u(title + gs_len(title), n);

  tp_i2c_wait_for_touch_release();

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer4);
  display_copy_rect_from_screen(0, 0, 800, 480);

  if(scope_text_keyboard(title, t, GEN_MEM_NAME - 1))
  {
    gs_copy(gen_prof.mem_name[n], t, GEN_MEM_NAME);

    gs_copy(key, "name", sizeof(key));
    gen_put_u(key + 4, n);

    if(gen_profile_set_key("[memory]", key, t))
    {
      gs_copy(gpn_msg, "Name saved in the profile", sizeof(gpn_msg));
      glog_begin();
      glog_s("Memory ");
      glog_dec(n);
      glog_s(" named: ");
      glog_s(t);
      glog_end();
    }
    else
    {
      gs_copy(gpn_msg, "Name NOT saved (card?)", sizeof(gpn_msg));
    }
  }

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_source_buffer(displaybuffer4);
  display_copy_rect_to_screen(0, 0, 800, 480);
}
#endif
//v1.01h2: (copy of g6, changed) name of a position with the text keyboard (full screen, the screen kept in
//displaybuffer4), opened by a tap on the yellow name box; written into the profile ([memory] name<n>=) and kept in RAM;
//an empty name deletes name<n>= from the profile
static void gpn_name_edit(uint32 n)
{
  char   t[GEN_MEM_NAME];
  char   title[48];
  char   key[12];
  uint32 ok;

  if(n >= GEN_MAX_MEM)
    return;

  gs_copy(t, gen_prof.mem_name[n], sizeof(t));
  gs_copy(title, "Name of memory position ", sizeof(title));
  gen_put_u(title + gs_len(title), n);
  gs_copy(title + gs_len(title), " (empty = delete)", sizeof(title) - gs_len(title));

  tp_i2c_wait_for_touch_release();

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffer4);
  display_copy_rect_from_screen(0, 0, 800, 480);

  scope_kb_allow_empty = 1;
  ok = scope_text_keyboard(title, t, GEN_MEM_NAME - 1);
  scope_kb_allow_empty = 0;

  if(ok)
  {
    gs_copy(gen_prof.mem_name[n], t, GEN_MEM_NAME);

    gs_copy(key, "name", sizeof(key));
    gen_put_u(key + 4, n);

    gen_set_key_delete = (t[0] == 0);
    ok = gen_profile_set_key("[memory]", key, t);
    gen_set_key_delete = 0;

    if(ok)
    {
      gs_copy(gpn_msg, t[0] ? "Name saved in the profile" : "Name deleted from the profile", sizeof(gpn_msg));
      glog_begin();
      glog_s("Memory ");
      glog_dec(n);
      glog_s(t[0] ? " named: " : " name deleted");
      glog_s(t);
      glog_end();
    }
    else
    {
      gs_copy(gpn_msg, "Name NOT saved (card?)", sizeof(gpn_msg));
    }
  }

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_source_buffer(displaybuffer4);
  display_copy_rect_to_screen(0, 0, 800, 480);
}

//v1.01h2: a text added to d (size bytes) without its leading blanks (make_freq_to_long_text aligns with blanks)
static void gpn_cat(char *d, const char *a, uint32 size)
{
  uint32 l = gs_len(d);

  while(*a == ' ')
    a++;

  if(l < size)
    gs_copy(d + l, a, size - l);
}

//v1.01h2: status line of a memory position: "<prefix> 7: name, 1.000kHz 50% Sine 5.000V 0.000V" (the values the
//profile can set on the chosen channel; all = 0: only frequency and duty)
static void gpn_mem_status(const char *prefix, uint32 n, GENEXTSTATE *es, uint32 all)
{
  char   v[24];
  uint32 c = gen_ch;

  gs_copy(gpn_msg, prefix, sizeof(gpn_msg));
#if 0 //v1.01h4: gpn_cat skips leading blanks, the blank was lost ("Loaded3")
  gpn_cat(gpn_msg, " ", sizeof(gpn_msg));
#endif
  gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));     //v1.01h4
  gen_put_u(v, n);
  gpn_cat(gpn_msg, v, sizeof(gpn_msg));

  if(gen_mem_name(n)[0] || es)
    gpn_cat(gpn_msg, ":", sizeof(gpn_msg));

  if(gen_mem_name(n)[0])
  {
    gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
    gs_copy(gpn_msg + gs_len(gpn_msg), gen_mem_name(n), sizeof(gpn_msg) - gs_len(gpn_msg));

    if(es)
      gpn_cat(gpn_msg, ",", sizeof(gpn_msg));
  }

  if(!es)
    return;

  if(gen_prof.cmd[c][GC_FREQ][0])
  {
    make_freq_to_long_text(v, es->freq);
    gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
    gpn_cat(gpn_msg, v, sizeof(gpn_msg));
  }

  if(gen_prof.cmd[c][GC_DUTY][0])
  {
    gen_put_u(v, es->duty);
    gs_copy(v + gs_len(v), "%", sizeof(v) - gs_len(v));
    gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
    gpn_cat(gpn_msg, v, sizeof(gpn_msg));
  }

  if(!all)
    return;

  if(gen_prof.cmd[c][GC_WAVE][0] && (es->wave < gen_prof.nwaves))
  {
    gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
    gpn_cat(gpn_msg, gen_prof.wavename[es->wave], sizeof(gpn_msg));
  }

  if(gen_prof.cmd[c][GC_AMPL][0])
  {
    make_volt_to_long_text(v, es->ampl);
    gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
    gpn_cat(gpn_msg, v, sizeof(gpn_msg));
  }

  if(gen_prof.cmd[c][GC_OFFSET][0])
  {
    v[0] = (es->offset < 0) ? '-' : '+';
    make_volt_to_long_text(&v[1], (uint32)((es->offset < 0) ? -es->offset : es->offset));

    //The sign right before the number
    {
      uint32 k = 1;

      while(v[k] == ' ')
        k++;

      if(k > 1)
      {
        v[k - 1] = v[0];
        v[0] = ' ';
      }
    }

    gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
    gpn_cat(gpn_msg, v, sizeof(gpn_msg));
  }
}

//v1.01h1: a toggle / button whose text does not fit a half row (font_3) gets the whole row
static uint32 gpn_item_full(GENITEM *it)
{
  char t[40];

  gs_copy(t, it->label, sizeof(t));

  if(it->kind == GIT_TOGGLE)
  {
    gs_copy(t + gs_len(t), " ", sizeof(t) - gs_len(t));
    gs_copy(t + gs_len(t), (gs_len(it->ton) > gs_len(it->toff)) ? it->ton : it->toff, sizeof(t) - gs_len(t));
  }

  display_set_font(&font_3);
  return(gs_text_w(t) > (GPN_HALF_W - 12));
}

//Height of a group's items (for the frame): toggles and buttons 2 per row, monitors 2 rows each
static uint32 gpn_group_h(uint32 g)
{
  uint32 i, h = 0, half = 0;

  for(i = 0; i < gen_prof.nitem; i++)
  {
    GENITEM *it = &gen_prof.item[i];

    if(it->group != g)
      continue;

    if(it->kind == GIT_MONITOR)
    {
      if(half)
      {
        h += GPN_BTN_H + GPN_GAP;
        half = 0;
      }

#if 0 //v1.01h4: a bigger gap under the label
      h += 16 + GPN_BTN_H + GPN_GAP;
#endif
      h += GPN_MON_LBL_H + GPN_BTN_H + GPN_GAP;     //v1.01h4
    }
    else if(it->kind == GIT_VALUE)
    {
      //v1.01g7: a value: one full row
      if(half)
      {
        h += GPN_BTN_H + GPN_GAP;
        half = 0;
      }

      h += GPN_BTN_H + GPN_GAP;
    }
    else if(gpn_item_full(it))
    {
      //v1.01h1: a long label: one full row
      if(half)
      {
        h += GPN_BTN_H + GPN_GAP;
        half = 0;
      }

      h += GPN_BTN_H + GPN_GAP;
    }
    else
    {
      if(!half)
        half = 1;
      else
      {
        h += GPN_BTN_H + GPN_GAP;
        half = 0;
      }
    }
  }

  if(half)
    h += GPN_BTN_H + GPN_GAP;

  return(h);
}

//v1.01g7: GPN_STAT_H / GPN_STAT_Y defined at the top (v1.01g8)

//v1.01g7: text of a value item (Hz as frequency, else the number and the unit)
static void gpn_value_text(char *t, GENITEM *it)
{
  if(gs_eq_nocase(it->ton, "Hz"))
  {
    char   f[24];
    uint32 k = 0;

    make_freq_to_long_text(f, (it->num < 0) ? 0 : (uint32)it->num);

    //v1.01h0: without the leading blanks (the text was not centred in its box)
    while(f[k] == ' ')
      k++;

    gs_copy(t, &f[k], 24);
    return;
  }

  if(it->num < 0)
  {
    t[0] = '-';
    gen_put_u(&t[1], (uint32)(-it->num));
  }
  else
  {
    gen_put_u(t, (uint32)it->num);
  }

  if(it->ton[0])
  {
    gs_copy(t + gs_len(t), " ", 4);
    gs_copy(t + gs_len(t), it->ton, 8);
  }
}

//v1.01h2: rows of a group (as gpn_group_h counts them: a monitor, a value and a full row button are one row each,
//two half row buttons one row)
static uint32 gpn_group_rows(uint32 g)
{
  uint32 i, n = 0, half = 0;

  for(i = 0; i < gen_prof.nitem; i++)
  {
    GENITEM *it = &gen_prof.item[i];

    if(it->group != g)
      continue;

    if((it->kind == GIT_MONITOR) || (it->kind == GIT_VALUE) || gpn_item_full(it))
    {
      if(half)
      {
        n++;
        half = 0;
      }

      n++;
    }
    else if(!half)
    {
      half = 1;
    }
    else
    {
      n++;
      half = 0;
    }
  }

  return(n + half);
}

//v1.01g8: end (y) of the Memory column and of the group column, the same way as they are drawn
static uint32 gpn_left_end(void)
{
  uint32 y = GPN_Y + 4;

  if(gen_prof.mem_count && (gen_prof.mem_save[0] || gen_prof.mem_load[0]))
  {
    uint32 nuser = (gen_prof.mem_count > gen_prof.mem_user_from) ? (gen_prof.mem_count - gen_prof.mem_user_from) : 0;
    uint32 rows  = (nuser + 3) / 4;

#if 0 //v1.01h1: the new sizes
    y += 20 + (gen_prof.mem_nspec * (17 + GPN_BTN_H + 4)) + 2 + (rows * 29) + (nuser ? (3 + GPN_BTN_H + 4 + GPN_BTN_H) : 0) + 6;   //v1.01h0: name box
#endif
    y += 22 + (gen_prof.mem_nspec * (20 + GPN_MB_H + 6)) + (rows * 34) + (nuser ? (2 + GPN_MB_H + 6 + GPN_MB_H) : 0) + 8;
  }

  return(y);
}

static uint32 gpn_right_end(void)
{
  uint32 y = GPN_Y + 4, g;

  for(g = 0; g < gen_prof.ngroup; g++)
    y += 20 + gpn_group_h(g) + 2 + ((g + 1) < gen_prof.ngroup ? 8 : 0);

  return(y);
}

static uint32 gpn_stat_y = GPN_STAT_Y;     //v1.01g8: the status line right under the columns

static void gen_panel_draw_tmp(void)
{
  uint32 x, y, i, g;
#if 0 //v1.01g7: the status line has its own frame at the bottom
  uint32 ybot = GPN_Y + GPN_H - 18;
#endif
#if 0 //v1.01g8: the columns end level, the panel as high as its content
  uint32 ybot = GPN_STAT_Y - 4;
#endif
  uint32 lend = gpn_left_end();
  uint32 rend = gpn_right_end();
  uint32 ybot = (lend > rend) ? lend : rend;
  uint32 ph;
  char   t[40];

  //Not higher than the room
  if(ybot > (GPN_STAT_Y - 4))
    ybot = GPN_STAT_Y - 4;

  gpn_stat_y = ybot + 4;
  ph = (gpn_stat_y + GPN_STAT_H + 4) - GPN_Y;

  display_set_screen_buffer(displaybuffertmp);

  gpn_nhit = 0;

  //The screen under the whole room first (below a shorter panel it stays visible)
  display_set_source_buffer(displaybuffer1);
  display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);

  //Internal generator: no panel
  if(!gen_ext)
    return;

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(GPN_X, GPN_Y, GPN_W, ph);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rect(GPN_X, GPN_Y, GPN_W, ph);

  //Left column: Memory
  x = GPN_LX;
  y = GPN_Y + 4;

#if 0 //v1.01h1: narrower memory column of g6..h0, replaced below
  if(gen_prof.mem_count && (gen_prof.mem_save[0] || gen_prof.mem_load[0]))
  {
    uint32 nuser = (gen_prof.mem_count > gen_prof.mem_user_from) ? (gen_prof.mem_count - gen_prof.mem_user_from) : 0;
    uint32 rows  = (nuser + 3) / 4;
    uint32 sel   = gpn_user_pos();
    uint32 h     = ybot - y;

    gpn_frame(x, GPN_LW, y, h, "Memory", GPN_MEM_COLOR);
    y += 20;

    //Special positions: label in its colour, then Save / Load (/ Set)
    for(i = 0; i < gen_prof.mem_nspec; i++)
    {
      uint32 n = gen_prof.mem_spec_n[i];
      uint32 hasset = gen_prof.mem_set[0] && gen_mem_is_set(n);
      uint32 bw = hasset ? 44 : 68;

      display_set_font(&font_3);
      display_set_fg_color(gpn_spec_color(i));
      gs_copy(t, gen_prof.mem_spec_label[i], sizeof(t));
      gs_copy(t + gs_len(t), " (", sizeof(t) - gs_len(t));
      gen_put_u(t + gs_len(t), n);
      gs_copy(t + gs_len(t), ")", sizeof(t) - gs_len(t));
      display_text(x + 6, y, (int8 *)t);

      //Used mark
      if(gen_mem_used & (1 << n))
      {
        display_set_fg_color(gpn_spec_color(i));
        display_fill_rect(x + GPN_LW - 12, y + 4, 5, 5);
      }

      y += 17;

      if(gen_prof.mem_save[0])
      {
        gpn_act(x + 4, y, bw, GPN_BTN_H, "Save", GPN_SAVE_EDGE, &font_3);
        gpn_add(x + 4, y, bw, GPN_BTN_H, GPH_SPEC_SAVE, i);
      }

      if(gen_prof.mem_load[0])
      {
        gpn_act(x + 8 + bw, y, bw, GPN_BTN_H, "Load", GPN_LOAD_EDGE, &font_3);
        gpn_add(x + 8 + bw, y, bw, GPN_BTN_H, GPH_SPEC_LOAD, i);
      }

      if(hasset)
      {
        gpn_act(x + 12 + (2 * bw), y, bw, GPN_BTN_H, "Set", GPN_SET_EDGE, &font_3);
        gpn_add(x + 12 + (2 * bw), y, bw, GPN_BTN_H, GPH_SPEC_SET, i);
      }

      y += GPN_BTN_H + 4;
    }

    //User positions: 4 per row, font_3, the chosen one filled, a dot = saved from the scope
    y += 2;

    for(i = 0; i < nuser; i++)
    {
      uint32 n  = gen_prof.mem_user_from + i;
      uint32 cx = x + 5 + ((i % 4) * 35);
      uint32 cy = y + ((i / 4) * 29);

      gen_put_u(t, n);
      gs_button(cx, cy, 32, 26, t, (n == sel) ? GPN_MEM_COLOR : 0x00283048, (n == sel) ? GPN_MEM_COLOR : 0x00405070,
                (n == sel) ? BLACK_COLOR : WHITE_COLOR, &font_3);

      if(gen_mem_used & (1 << n))
      {
        display_set_fg_color((n == sel) ? BLACK_COLOR : YELLOW_COLOR);
        display_fill_rect(cx + 25, cy + 3, 3, 3);
      }

      gpn_add(cx, cy, 32, 26, GPH_CELL, n);
    }

    y += rows * 29;

    //Name of the chosen position (hold a number to give it a name)
    if(nuser)
    {
#if 0 //v1.01h0: in a yellow box as wide as the column, font_3, the same gaps as the buttons
      display_set_font(&font_2);
      display_set_fg_color(0x00A0A0A0);
      gs_copy(t, gen_mem_name(sel)[0] ? gen_mem_name(sel) : "hold a number = name", sizeof(t));
      gen_text_cut(x + 6, y + 1, t, 20);
      y += 16;
#endif
      y += 3;
      display_set_fg_color(0x00282400);
      display_fill_rounded_rect(x + 4, y, GPN_LW - 8, GPN_BTN_H, 3);
      display_set_fg_color(0x00E0C000);
      display_draw_rounded_rect(x + 4, y, GPN_LW - 8, GPN_BTN_H, 3);
      display_set_font(&font_3);
      display_set_fg_color(gen_mem_name(sel)[0] ? YELLOW_COLOR : 0x00808060);
      gs_text_trim_c(x + 4, y, GPN_LW - 8, GPN_BTN_H, gen_mem_name(sel)[0] ? gen_mem_name(sel) : "hold a number = name");
      y += GPN_BTN_H + 4;

      //Save n / Load n
      gs_copy(t, "Save ", sizeof(t));
      gen_put_u(t + gs_len(t), sel);

      if(gen_prof.mem_save[0])
      {
        gpn_act(x + 4, y, 68, GPN_BTN_H, t, GPN_SAVE_EDGE, &font_3);
        gpn_add(x + 4, y, 68, GPN_BTN_H, GPH_USER_SAVE, 0);
      }

      gs_copy(t, "Load ", sizeof(t));
      gen_put_u(t + gs_len(t), sel);

      if(gen_prof.mem_load[0])
      {
        gpn_act(x + 76, y, 68, GPN_BTN_H, t, GPN_LOAD_EDGE, &font_3);
        gpn_add(x + 76, y, 68, GPN_BTN_H, GPH_USER_LOAD, 0);
      }
    }
  }

#endif
  //v1.01h1: wider, bigger buttons; the label of a special position on its own line with room under it
  if(gen_prof.mem_count && (gen_prof.mem_save[0] || gen_prof.mem_load[0]))
  {
    uint32 nuser = (gen_prof.mem_count > gen_prof.mem_user_from) ? (gen_prof.mem_count - gen_prof.mem_user_from) : 0;
    uint32 rows  = (nuser + 3) / 4;
    uint32 sel   = gpn_user_pos();
    uint32 h     = ybot - y;
    uint32 bw    = (GPN_LW - 14) / 2;     //Save / Load

    gpn_frame(x, GPN_LW, y, h, "Memory", GPN_MEM_COLOR);
    y += 22;

    //Special positions: label in its colour, then Save / Load
    for(i = 0; i < gen_prof.mem_nspec; i++)
    {
      uint32 n = gen_prof.mem_spec_n[i];

      display_set_font(&font_3);
      display_set_fg_color(gpn_spec_color(i));
#if 0 //v1.01h2: only the label (e.g. "Power on parameters"), without " (0)"
      gs_copy(t, gen_prof.mem_spec_label[i], sizeof(t));
      gs_copy(t + gs_len(t), " (", sizeof(t) - gs_len(t));
      gen_put_u(t + gs_len(t), n);
      gs_copy(t + gs_len(t), ")", sizeof(t) - gs_len(t));
#endif
      gs_copy(t, gen_prof.mem_spec_label[i], sizeof(t));     //v1.01h2
      display_text(x + 8, y, (int8 *)t);

      //Used mark
      if(gen_mem_used & (1 << n))
      {
        display_set_fg_color(gpn_spec_color(i));
        display_fill_rect(x + GPN_LW - 14, y + 4, 6, 6);
      }

      y += 20;

      if(gen_prof.mem_save[0])
      {
        gpn_act(x + 5, y, bw, GPN_MB_H, "Save", GPN_SAVE_EDGE, &font_3);
        gpn_add(x + 5, y, bw, GPN_MB_H, GPH_SPEC_SAVE, i);
      }

      if(gen_prof.mem_load[0])
      {
        gpn_act(x + 9 + bw, y, bw, GPN_MB_H, "Load", GPN_LOAD_EDGE, &font_3);
        gpn_add(x + 9 + bw, y, bw, GPN_MB_H, GPH_SPEC_LOAD, i);
      }

      y += GPN_MB_H + 6;
    }

    //User positions: 4 per row, 42 x 30, font_4, the chosen one filled, a dot = saved from the scope
    for(i = 0; i < nuser; i++)
    {
      uint32 n  = gen_prof.mem_user_from + i;
      uint32 cx = x + 6 + ((i % 4) * 45);
      uint32 cy = y + ((i / 4) * 34);

      gen_put_u(t, n);
      gs_button(cx, cy, 42, 30, t, (n == sel) ? GPN_MEM_COLOR : 0x00283048, (n == sel) ? GPN_MEM_COLOR : 0x00405070,
                (n == sel) ? BLACK_COLOR : WHITE_COLOR, &font_4);

      if(gen_mem_used & (1 << n))
      {
        display_set_fg_color((n == sel) ? BLACK_COLOR : YELLOW_COLOR);
        display_fill_rect(cx + 34, cy + 4, 4, 4);
      }

      gpn_add(cx, cy, 42, 30, GPH_CELL, n);
    }

    y += rows * 34;

    //Name of the chosen position in a yellow box as wide as the column, then Save n / Load n, the same gaps
    if(nuser)
    {
      y += 2;
      display_set_fg_color(0x00282400);
      display_fill_rounded_rect(x + 5, y, GPN_LW - 10, GPN_MB_H, 3);
      display_set_fg_color(0x00E0C000);
      display_draw_rounded_rect(x + 5, y, GPN_LW - 10, GPN_MB_H, 3);
      display_set_font(&font_3);
#if 0 //v1.01h2: "Position 7" or "7: name", a tap on the box gives the name
      display_set_fg_color(gen_mem_name(sel)[0] ? YELLOW_COLOR : 0x00808060);
      gs_text_trim_c(x + 5, y, GPN_LW - 10, GPN_MB_H, gen_mem_name(sel)[0] ? gen_mem_name(sel) : "hold a number = name");
#endif
      if(gen_mem_name(sel)[0])
      {
        gen_put_u(t, sel);
        gs_copy(t + gs_len(t), ": ", sizeof(t) - gs_len(t));
        gs_copy(t + gs_len(t), gen_mem_name(sel), sizeof(t) - gs_len(t));
      }
      else
      {
        gs_copy(t, "Position ", sizeof(t));
        gen_put_u(t + gs_len(t), sel);
      }

      display_set_fg_color(gen_mem_name(sel)[0] ? YELLOW_COLOR : 0x00A0A080);
      gs_text_trim_c(x + 5, y, GPN_LW - 10, GPN_MB_H, t);
      gpn_add(x + 5, y, GPN_LW - 10, GPN_MB_H, GPH_NAME, sel);
      y += GPN_MB_H + 6;

      gs_copy(t, "Save ", sizeof(t));
      gen_put_u(t + gs_len(t), sel);

      if(gen_prof.mem_save[0])
      {
        gpn_act(x + 5, y, bw, GPN_MB_H, t, GPN_SAVE_EDGE, &font_3);
        gpn_add(x + 5, y, bw, GPN_MB_H, GPH_USER_SAVE, 0);
      }

      gs_copy(t, "Load ", sizeof(t));
      gen_put_u(t + gs_len(t), sel);

      if(gen_prof.mem_load[0])
      {
        gpn_act(x + 9 + bw, y, bw, GPN_MB_H, t, GPN_LOAD_EDGE, &font_3);
        gpn_add(x + 9 + bw, y, bw, GPN_MB_H, GPH_USER_LOAD, 0);
      }
    }
  }

#if 0 //v1.01h2: the rows of the groups spread over the whole column, measured values in font_5
  //Right column: the groups
  x = GPN_RX;
  y = GPN_Y + 4;

  for(g = 0; g < gen_prof.ngroup; g++)
  {
    uint32 c = gen_prof.grp_color[g];
    uint32 h = 20 + gpn_group_h(g) + 2;
    uint32 half = 0;

    if((y + h) > ybot)
      break;

    //v1.01g8: the last group down to the common bottom
    if((g + 1) == gen_prof.ngroup)
      h = ybot - y;

    gpn_frame(x, GPN_RW, y, h, gen_prof.grp_name[g], c);
    y += 20;

    for(i = 0; i < gen_prof.nitem; i++)
    {
      GENITEM *it = &gen_prof.item[i];

      if(it->group != g)
        continue;

      if(it->kind == GIT_VALUE)
      {
        //v1.01g7: label, value box (tap = keyboard), < > for values that are not a frequency
        uint32 hz = gs_eq_nocase(it->ton, "Hz");

        if(half)
        {
          y += GPN_BTN_H + GPN_GAP;
          half = 0;
        }

        display_set_font(&font_3);
        display_set_fg_color(WHITE_COLOR);
        display_text(x + 8, y + 4, (int8 *)it->label);

        gpn_value_text(t, it);

        if(hz)
        {
          gs_button(x + 58, y, 132, GPN_BTN_H, t, 0x00282828, c, WHITE_COLOR, &font_3);
          gpn_add(x + 58, y, 132, GPN_BTN_H, GPH_ITEM, i);
        }
        else
        {
          gpn_btn(x + 58, y, 28, "<", c, 0, &font_3);
          gpn_add(x + 58, y, 28, GPN_BTN_H, GPH_VAL_DN, i);
          gs_button(x + 90, y, 70, GPN_BTN_H, t, 0x00282828, c, WHITE_COLOR, &font_3);
          gpn_add(x + 90, y, 70, GPN_BTN_H, GPH_ITEM, i);
          gpn_btn(x + 164, y, 28, ">", c, 0, &font_3);
          gpn_add(x + 164, y, 28, GPN_BTN_H, GPH_VAL_UP, i);
        }

        y += GPN_BTN_H + GPN_GAP;
      }
      else if(it->kind == GIT_MONITOR)
      {
        if(half)
        {
          y += GPN_BTN_H + GPN_GAP;
          half = 0;
        }

        //Label, then the switch and the value
        display_set_font(&font_3);
        display_set_fg_color(WHITE_COLOR);
        display_text(x + 8, y, (int8 *)it->label);
        y += 16;

        if(it->sw)
        {
          gpn_btn(x + 6, y, 50, gpn_on[i] ? "ON" : "OFF", c, gpn_on[i], &font_3);
          gpn_add(x + 6, y, 50, GPN_BTN_H, GPH_ITEM, i);
        }

        display_set_font(&font_4);
        display_set_fg_color((gpn_on[i] || !it->sw) ? GREEN_COLOR : 0x00707070);
        display_text(x + (it->sw ? 64 : 8), y + 4, (int8 *)((gpn_on[i] || !it->sw) ? (gpn_val[i][0] ? gpn_val[i] : "-") : "off"));

        y += GPN_BTN_H + GPN_GAP;
      }
      else
      {
#if 0 //v1.01h1: half width by GPN_HALF_W, a long text over the whole row
        uint32 bx = x + (half ? 101 : 6);
#endif
        uint32 full = gpn_item_full(it);
        uint32 bw, bx;

        if(full && half)
        {
          y += GPN_BTN_H + GPN_GAP;
          half = 0;
        }

        bw = full ? (GPN_RW - 12) : GPN_HALF_W;
        bx = x + (half ? (12 + GPN_HALF_W) : 6);

        if(it->kind == GIT_TOGGLE)
        {
          gs_copy(t, it->label, sizeof(t));
          gs_copy(t + gs_len(t), " ", sizeof(t) - gs_len(t));
          gs_copy(t + gs_len(t), gpn_on[i] ? it->ton : it->toff, sizeof(t) - gs_len(t));
          gpn_btn(bx, y, bw, t, c, gpn_on[i], &font_3);
        }
        else
        {
          gpn_btn(bx, y, bw, it->label, c, 0, &font_3);
        }

        gpn_add(bx, y, bw, GPN_BTN_H, GPH_ITEM, i);

        if(full)
        {
          y += GPN_BTN_H + GPN_GAP;
          continue;
        }

        if(half)
        {
          y += GPN_BTN_H + GPN_GAP;
          half = 0;
        }
        else
        {
          half = 1;
        }
      }
    }

    if(half)
      y += GPN_BTN_H + GPN_GAP;

    y += 8;
  }

#endif
  //v1.01h2: (copy of h1, changed) right column: the groups; the room left under them is shared by all rows (ex px
  //each, half of it above the first row of a group), measured values in font_5 (font_4 when too wide)
  x = GPN_RX;
  y = GPN_Y + 4;

  {
    uint32 nrows = 0, ex = 0, rstep;

    for(g = 0; g < gen_prof.ngroup; g++)
      nrows += gpn_group_rows(g);

    if(nrows && (ybot > rend))
      ex = (ybot - rend) / nrows;

    rstep = GPN_BTN_H + GPN_GAP + ex;

    for(g = 0; g < gen_prof.ngroup; g++)
    {
      uint32 c = gen_prof.grp_color[g];
      uint32 h = 20 + gpn_group_h(g) + (gpn_group_rows(g) * ex) + 2;
      uint32 half = 0;

      if((y + h) > ybot)
        break;

      //The last group down to the common bottom
      if((g + 1) == gen_prof.ngroup)
        h = ybot - y;

      gpn_frame(x, GPN_RW, y, h, gen_prof.grp_name[g], c);
      y += 20 + (ex / 2);

      for(i = 0; i < gen_prof.nitem; i++)
      {
        GENITEM *it = &gen_prof.item[i];

        if(it->group != g)
          continue;

        if(it->kind == GIT_VALUE)
        {
          //Label, value box (tap = keyboard), < > for values that are not a frequency
          uint32 hz = gs_eq_nocase(it->ton, "Hz");

          if(half)
          {
            y += rstep;
            half = 0;
          }

          display_set_font(&font_3);
          display_set_fg_color(WHITE_COLOR);
          display_text(x + 8, y + 4, (int8 *)it->label);

          gpn_value_text(t, it);

          if(hz)
          {
            gs_button(x + 58, y, 132, GPN_BTN_H, t, 0x00282828, c, WHITE_COLOR, &font_3);
            gpn_add(x + 58, y, 132, GPN_BTN_H, GPH_ITEM, i);
          }
          else
          {
            gpn_btn(x + 58, y, 28, "<", c, 0, &font_3);
            gpn_add(x + 58, y, 28, GPN_BTN_H, GPH_VAL_DN, i);
            gs_button(x + 90, y, 70, GPN_BTN_H, t, 0x00282828, c, WHITE_COLOR, &font_3);
            gpn_add(x + 90, y, 70, GPN_BTN_H, GPH_ITEM, i);
            gpn_btn(x + 164, y, 28, ">", c, 0, &font_3);
            gpn_add(x + 164, y, 28, GPN_BTN_H, GPH_VAL_UP, i);
          }

          y += rstep;
        }
        else if(it->kind == GIT_MONITOR)
        {
          const char *v;
          uint32      vx = x + (it->sw ? 64 : 8);

          if(half)
          {
            y += rstep;
            half = 0;
          }

          //Label, then the switch and the value
          display_set_font(&font_3);
          display_set_fg_color(WHITE_COLOR);
          display_text(x + 8, y, (int8 *)it->label);
#if 0 //v1.01h4: a bigger gap under the label
          y += 16;
#endif
          y += GPN_MON_LBL_H;     //v1.01h4

          if(it->sw)
          {
            gpn_btn(x + 6, y, 50, gpn_on[i] ? "ON" : "OFF", c, gpn_on[i], &font_3);
            gpn_add(x + 6, y, 50, GPN_BTN_H, GPH_ITEM, i);
          }

          v = (gpn_on[i] || !it->sw) ? (gpn_val[i][0] ? gpn_val[i] : "-") : "off";

          while(*v == ' ')
            v++;

          display_set_fg_color((gpn_on[i] || !it->sw) ? GREEN_COLOR : 0x00707070);
          display_set_font(&font_5);

          if(gs_text_w(v) <= ((x + GPN_RW - 4) - vx))
          {
            display_text(vx, y, (int8 *)v);
          }
          else
          {
            display_set_font(&font_4);
            display_text(vx, y + 4, (int8 *)v);
          }

          y += rstep;
        }
        else
        {
          uint32 full = gpn_item_full(it);
          uint32 bw, bx;

          if(full && half)
          {
            y += rstep;
            half = 0;
          }

          bw = full ? (GPN_RW - 12) : GPN_HALF_W;
          bx = x + (half ? (12 + GPN_HALF_W) : 6);

          if(it->kind == GIT_TOGGLE)
          {
            gs_copy(t, it->label, sizeof(t));
            gs_copy(t + gs_len(t), " ", sizeof(t) - gs_len(t));
            gs_copy(t + gs_len(t), gpn_on[i] ? it->ton : it->toff, sizeof(t) - gs_len(t));
            gpn_btn(bx, y, bw, t, c, gpn_on[i], &font_3);
          }
          else
          {
            gpn_btn(bx, y, bw, it->label, c, 0, &font_3);
          }

          gpn_add(bx, y, bw, GPN_BTN_H, GPH_ITEM, i);

          if(full)
          {
            y += rstep;
            continue;
          }

          if(half)
          {
            y += rstep;
            half = 0;
          }
          else
          {
            half = 1;
          }
        }
      }

      if(half)
        y += rstep;

      y += 8 - (ex / 2);
    }
  }

#if 0 //v1.01g7: in a yellow frame over the whole panel, a tap opens the log
  //The last message / answer over both columns
  display_set_font(&font_0);
  display_set_fg_color(YELLOW_COLOR);

  {
    char l1[43];

    gs_copy(l1, gpn_msg, sizeof(l1));
    display_text(GPN_X + 6, GPN_Y + GPN_H - 17, (int8 *)l1);
  }
#endif
  //v1.01g7: status: yellow frame over both columns, one line (42 characters), a tap opens the log window
  display_set_fg_color(0x00E0C000);
  display_draw_rounded_rect(GPN_X + 3, gpn_stat_y, GPN_W - 6, GPN_STAT_H, 3);   //v1.01g8: gpn_stat_y (was GPN_STAT_Y)
  gpn_add(GPN_X + 3, gpn_stat_y, GPN_W - 6, GPN_STAT_H, GPH_STATUS, 0);

  display_set_font(&font_0);
  display_set_fg_color(YELLOW_COLOR);

#if 0 //v1.01h2: 50 characters (font_0, 8 px each) fit the line
  {
    char l1[43];

    gs_copy(l1, gpn_msg[0] ? gpn_msg : "tap here for the log", sizeof(l1));
    display_text(GPN_X + 8, gpn_stat_y + 3, (int8 *)l1);
  }
#endif
  {
    char l1[51];     //v1.01h2

    gs_copy(l1, gpn_msg[0] ? gpn_msg : "tap here for the log", sizeof(l1));
    display_text(GPN_X + 8, gpn_stat_y + 3, (int8 *)l1);
  }
}

static void gpn_send(const char *tpl, uint32 n);

//v1.01g7: the commands of a value item ({val} = the new number, several separated by ';'), then kept in the profile
static void gpn_value_send(GENITEM *it)
{
  char   c[GEN_CMD_LEN];
  char   key[24];
  char   v[16];
  const char *p = it->a;

  gen_val_cur = it->num;

  glog_begin();
  glog_s("Panel: ");
  glog_s(it->label);
  glog_s(" = ");
  glog_dec(it->num);
  glog_s(" ");
  glog_s(it->ton);
  glog_end();

  while(*p)
  {
    uint32 k = 0;

    while(*p && (*p != ';') && (k < (sizeof(c) - 1)))
      c[k++] = *p++;

    c[k] = 0;

    if(c[0])
      gpn_send(c, gen_mem_slot);

    if(*p == ';')
      p++;
  }

  //The number into the profile (set <label>=), so it is there after the next start
  gs_copy(key, "set ", sizeof(key));
  gs_copy(key + 4, it->label, sizeof(key) - 4);

  if(it->num < 0)
  {
    v[0] = '-';
    gen_put_u(&v[1], (uint32)(-it->num));
  }
  else
  {
    gen_put_u(v, (uint32)it->num);
  }

  {
    char sec[24];

    gs_copy(sec, "[group ", sizeof(sec));
    gs_copy(sec + gs_len(sec), gen_prof.grp_name[it->group], sizeof(sec) - gs_len(sec));
    gs_copy(sec + gs_len(sec), "]", sizeof(sec) - gs_len(sec));
    gen_profile_set_key(sec, key, v);
  }

  gpn_value_text(c, it);
  gs_copy(gpn_msg, it->label, sizeof(gpn_msg));
  gs_copy(gpn_msg + gs_len(gpn_msg), " = ", sizeof(gpn_msg) - gs_len(gpn_msg));
  gs_copy(gpn_msg + gs_len(gpn_msg), c, sizeof(gpn_msg) - gs_len(gpn_msg));
}

//v1.01g7: values with a read command (e.g. ct): read from the generator when the link is ready
static void gen_panel_values_read(void)
{
  uint32 i;

  for(i = 0; i < gen_prof.nitem; i++)
  {
    GENITEM *it = &gen_prof.item[i];
    char     ans[48];
    int64    v;

    if((it->kind != GIT_VALUE) || !it->b[0])
      continue;

    if(gen_query(it->b, ans, sizeof(ans)) && it->c[0] && gen_parse_reply(it->c, ans, &v))
    {
      it->num = (int32)v;

      glog_begin();
      glog_s("READ ");
      glog_s(it->b);
      glog_s(" = ");
      glog_dec(it->num);
      glog_s(" (");
      glog_s(it->label);
      glog_s(")");
      glog_end();
    }
  }
}

static void gen_panel_redraw(void)
{
  gen_panel_draw_tmp();

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(GPN_X, GPN_Y, GPN_W + 1, GPN_H + 1);
}

//The answer of the last command for the message line (text part of the last RX log line)
static void gpn_msg_from_log(const char *prefix)
{
  gs_copy(gpn_msg, prefix, sizeof(gpn_msg));

  if(glog_count)
  {
    const char *l = glog_ring[(glog_head + GLOG_LINES - 1) % GLOG_LINES];

    if(gs_prefix_nocase(&l[GLOG_TIME_W], "RX ", 3))
    {
      const char *q = &l[GLOG_TIME_W];
      char   ans[24];
      uint32 k = 0;

      while(*q && (*q != ':'))
        q++;

      if(*q == ':')
        q += 2;

      while(*q && (*q != '|') && (k < (sizeof(ans) - 1)))
        ans[k++] = *q++;

      ans[k] = 0;
      gs_copy(gpn_msg + gs_len(gpn_msg), ": ", sizeof(gpn_msg) - gs_len(gpn_msg));
      gs_copy(gpn_msg + gs_len(gpn_msg), ans, sizeof(gpn_msg) - gs_len(gpn_msg));
    }
  }
}

//A command of the panel: the template formatted ({n} = memory position), max_len checked, sent, the answer logged
static void gpn_send(const char *tpl, uint32 n)
{
  char line[GEN_CMD_LEN + 16];

  gen_mem_slot = n;
  gen_format(line, sizeof(line), tpl);

  if(gen_prof.max_len && ((gs_len(line) + gs_len(gen_prof.eol)) > gen_prof.max_len))
  {
    glog_begin();
    glog_s("NOT SENT, longer than max_len: ");
    glog_s(line);
    glog_end();
    return;
  }

  gen_send_text(line);
}

//Measure switches of a group: off (and the group's monitor_off sent once when one was on)
static void gpn_monitors_off(uint32 g, uint32 except, uint32 send)
{
  uint32 i, was = 0;

  for(i = 0; i < gen_prof.nitem; i++)
  {
    GENITEM *it = &gen_prof.item[i];

    if((it->group == g) && (it->kind == GIT_MONITOR) && it->sw && gpn_on[i] && (i != except))
    {
      gpn_on[i] = 0;
      was = 1;
    }
  }

  if(was && send && gen_prof.grp_off[g][0])
  {
    glog_begin();
    glog_s("Panel: measuring off, ");
    glog_s(gen_prof.grp_off[g]);
    glog_end();

    //Several commands separated by ';'
    {
      char   c[GEN_CMD_LEN];
      const char *p = gen_prof.grp_off[g];

      while(*p)
      {
        uint32 k = 0;

        while(*p && (*p != ';') && (k < (sizeof(c) - 1)))
          c[k++] = *p++;

        c[k] = 0;

        if(c[0])
          gpn_send(c, gen_mem_slot);

        if(*p == ';')
          p++;
      }
    }
  }
}

//The menu closes: all measuring off, the generator back to its normal mode
static void gen_panel_close(void)
{
  uint32 g;

  if(!gen_ext || !gen_link_ok())
  {
    for(g = 0; g < GEN_MAX_ITEMS; g++)
      gpn_on[g] = (g < gen_prof.nitem) && (gen_prof.item[g].kind == GIT_TOGGLE) ? gpn_on[g] : 0;

    return;
  }

  for(g = 0; g < gen_prof.ngroup; g++)
    gpn_monitors_off(g, 0xFF, 1);
}

static uint32 gen_panel_touch(void)
{
  uint32 i;

  for(i = 0; i < gpn_nhit; i++)
  {
    GHIT  *h = &gpn_hit[i];
    char   t[40];

    if((xtouch < h->x) || (xtouch > (h->x + h->w)) || (ytouch < h->y) || (ytouch > (h->y + h->h)))
      continue;

    //Pressed look
    display_set_screen_buffer((uint16 *)maindisplaybuffer);
    display_set_fg_color(WHITE_COLOR);
    display_draw_rounded_rect(h->x, h->y, h->w, h->h, 3);

#if 0 //v1.01h2: a tap only chooses, the name by a tap on the name box
    //v1.01g6: a user position: a tap chooses it, holding it (0.7 s) gives it a name
    if(h->kind == GPH_CELL)
    {
      uint32 t0 = timer0_get_ticks(), held = 0;

      while(havetouch)
      {
        tp_i2c_read_status();

        if((timer0_get_ticks() - t0) > 700)
        {
          held = 1;
          break;
        }
      }

      gpn_user = h->index;

      if(held)
        gpn_name_edit(h->index);

      tp_i2c_wait_for_touch_release();
      gen_panel_redraw();
      return(1);
    }
#endif
    //v1.01h2: a user position: a tap chooses it (nothing is sent), the status line shows its data kept in RAM
    if(h->kind == GPH_CELL)
    {
      uint32 n = h->index;

      tp_i2c_wait_for_touch_release();
      gpn_user = n;
      gpn_mem_status("Position", n, ((n < GEN_MAX_MEM) && (gen_mem_have & (1 << n))) ? &gen_mem_es[n][gen_ch] : 0, 1);
      gen_panel_redraw();
      return(1);
    }

    //v1.01h2: the name box: the keyboard for the name of the chosen position
    if(h->kind == GPH_NAME)
    {
      gpn_name_edit(h->index);
      tp_i2c_wait_for_touch_release();
      gen_panel_redraw();
      return(1);
    }

    tp_i2c_wait_for_touch_release();

    //v1.01g7: the status line opens the log window (also without the Diagnostics switch)
    if(h->kind == GPH_STATUS)
    {
      gen_log_window();
      gen_menu_redraw();
      return(1);
    }

    if(!gen_link_ok())
    {
      gs_copy(gpn_msg, "Generator not ready", sizeof(gpn_msg));
      gen_panel_redraw();
      return(1);
    }

    switch(h->kind)
    {
      case GPH_SPEC_SAVE:
      case GPH_USER_SAVE:
      {
        uint32 n = (h->kind == GPH_SPEC_SAVE) ? gen_prof.mem_spec_n[h->index] : gpn_user_pos();

        //v1.01g6: a position of confirm= (Power ON) only after Yes
        if(gen_mem_confirm(n))
        {
#if 0 //v1.01h2: longer labels ("Power on parameters")
          char l2[48];
#endif
          char l2[64];     //v1.01h2

          gs_copy(l2, "Position ", sizeof(l2));
          gen_put_u(l2 + gs_len(l2), n);
          gs_copy(l2 + gs_len(l2), " (", sizeof(l2) - gs_len(l2));
          gs_copy(l2 + gs_len(l2), (h->kind == GPH_SPEC_SAVE) ? gen_prof.mem_spec_label[h->index] : "user", sizeof(l2) - gs_len(l2));
          gs_copy(l2 + gs_len(l2), ") is loaded at power on", sizeof(l2) - gs_len(l2));

          settings_confirm_frame = RED_COLOR;

          if(!settings_confirm("Overwrite the start setting of the generator?", l2, "with the values set now"))
          {
            gs_copy(gpn_msg, "Not saved", sizeof(gpn_msg));
            break;
          }
        }

        glog_begin();
        glog_s("Panel: save to memory ");
        glog_dec(n);
        glog_end();
        gpn_send(gen_prof.mem_save, n);
        gen_mem_used |= (1 << n);     //v1.01g6: mark (kept in the settings)

#if 0 //v1.01h2: the saved values in the status line
        gs_copy(t, "Saved to ", sizeof(t));
        gs_copy(t + gs_len(t), (h->kind == GPH_SPEC_SAVE) ? gen_prof.mem_spec_label[h->index] : "", sizeof(t) - gs_len(t));
        gs_copy(t + gs_len(t), " ", sizeof(t) - gs_len(t));
        gen_put_u(t + gs_len(t), n);
        gs_copy(gpn_msg, t, sizeof(gpn_msg));
#endif
        //v1.01h2: the values of the menu (both channels) kept in RAM for this position, shown in the status line
        if(n < GEN_MAX_MEM)
        {
          gen_mem_es[n][0] = gen_es[0];
          gen_mem_es[n][1] = gen_es[1];
          gen_mem_have |= (1 << n);
          gpn_mem_status("Saved", n, &gen_mem_es[n][gen_ch], 1);
        }
        break;
      }

      case GPH_SPEC_LOAD:
      case GPH_USER_LOAD:
      {
        uint32 n = (h->kind == GPH_SPEC_LOAD) ? gen_prof.mem_spec_n[h->index] : gpn_user_pos();

        glog_begin();
        glog_s("Panel: load memory ");
        glog_dec(n);
        glog_end();
        gpn_send(gen_prof.mem_load, n);

        //v1.01h2: the values kept in RAM at its Save go into the menu (the on / off state stays), the read ones
        //(frequency, duty) come from the generator below
        if((n < GEN_MAX_MEM) && (gen_mem_have & (1 << n)))
        {
          uint32 c;

          for(c = 0; c < 2; c++)
          {
            uint8 en = gen_es[c].enable;

            gen_es[c] = gen_mem_es[n][c];
            gen_es[c].enable = en;
            gen_es[c].bad = 0;
          }
        }

        //The generator has other values now: read what the profile can, the menu takes them
        gen_read_all(1);
        gen_menu_redraw();
        scope_generator_settings(0);

#if 0 //v1.01h2: the loaded values in the status line
        gs_copy(t, "Loaded ", sizeof(t));
        gs_copy(t + gs_len(t), (h->kind == GPH_SPEC_LOAD) ? gen_prof.mem_spec_label[h->index] : "", sizeof(t) - gs_len(t));
        gs_copy(t + gs_len(t), " ", sizeof(t) - gs_len(t));
        gen_put_u(t + gs_len(t), n);

        //v1.01g6: with the position's name
        if(gen_mem_name(n)[0])
        {
          gs_copy(t + gs_len(t), ": ", sizeof(t) - gs_len(t));
          gs_copy(t + gs_len(t), gen_mem_name(n), sizeof(t) - gs_len(t));
        }

        gs_copy(gpn_msg, t, sizeof(gpn_msg));
#endif
        //v1.01h2: all values when known from the Save, else only what was read (frequency, duty)
        gpn_mem_status("Loaded", n, &gen_es[gen_ch], (n < GEN_MAX_MEM) && (gen_mem_have & (1 << n)));
        break;
      }

      //v1.01g6: Set: the frequency of the menu to the generator (set=), then saved into this position
      case GPH_SPEC_SET:
      {
        uint32 n = gen_prof.mem_spec_n[h->index];
        char   f[20];

        glog_begin();
        glog_s("Panel: set ");
        glog_s(gen_prof.mem_spec_label[h->index]);
        glog_s(" to the menu frequency");
        glog_end();

        gpn_send(gen_prof.mem_set, n);
        gpn_send(gen_prof.mem_save, n);
        gen_mem_used |= (1 << n);

        make_freq_to_long_text(f, gen_es[gen_ch].freq);
        gs_copy(t, gen_prof.mem_spec_label[h->index], sizeof(t));
        gs_copy(t + gs_len(t), " = ", sizeof(t) - gs_len(t));
        gs_copy(t + gs_len(t), f, sizeof(t) - gs_len(t));
        gs_copy(gpn_msg, t, sizeof(gpn_msg));
        break;
      }

      //v1.01g7: < > of a value: one step
      case GPH_VAL_DN:
      case GPH_VAL_UP:
      {
        GENITEM *it = &gen_prof.item[h->index];

        if(h->kind == GPH_VAL_UP)
          it->num++;
        else if(it->num > 0)
          it->num--;

        gpn_value_send(it);
        break;
      }

      case GPH_ITEM:
      {
        uint32   k = h->index;
        GENITEM *it = &gen_prof.item[k];

        //v1.01g7: a value: the number with the keyboard
        if(it->kind == GIT_VALUE)
        {
          int32 n = gcw_number(it->num, it->ton);

          if(n >= 0)
          {
            it->num = n;
            gpn_value_send(it);
          }

          gen_menu_redraw();
          break;
        }

        if(it->kind == GIT_TOGGLE)
        {
          gpn_on[k] ^= 1;

          glog_begin();
          glog_s("Panel: ");
          glog_s(it->label);
          glog_s(" ");
          glog_s(gpn_on[k] ? it->ton : it->toff);
          glog_end();

          if(gpn_on[k] ? it->a[0] : it->b[0])
            gpn_send(gpn_on[k] ? it->a : it->b, gen_mem_slot);

          gs_copy(gpn_msg, it->label, sizeof(gpn_msg));
          gs_copy(gpn_msg + gs_len(gpn_msg), " ", sizeof(gpn_msg) - gs_len(gpn_msg));
          gs_copy(gpn_msg + gs_len(gpn_msg), gpn_on[k] ? it->ton : it->toff, sizeof(gpn_msg) - gs_len(gpn_msg));
        }
        else if(it->kind == GIT_BUTTON)
        {
          glog_begin();
          glog_s("Panel: ");
          glog_s(it->label);
          glog_end();
          gpn_send(it->a, gen_mem_slot);
          gpn_msg_from_log(it->label);
        }
        else if(it->sw)
        {
          //Measure switch: on = the others of an exclusive group off (no command, the new one switches the mode)
          if(!gpn_on[k])
          {
            if(gen_prof.grp_excl[it->group])
              gpn_monitors_off(it->group, k, 0);

            gpn_on[k] = 1;
            gpn_val[k][0] = 0;
            gpn_mon_time = 0;     //read at once

            glog_begin();
            glog_s("Panel: ");
            glog_s(it->label);
            glog_s(" on");
            glog_end();

            gs_copy(gpn_msg, it->label, sizeof(gpn_msg));
            gs_copy(gpn_msg + gs_len(gpn_msg), " on", sizeof(gpn_msg) - gs_len(gpn_msg));
          }
          else
          {
            uint32 j, other = 0;

            gpn_on[k] = 0;

            for(j = 0; j < gen_prof.nitem; j++)
              if((gen_prof.item[j].group == it->group) && (gen_prof.item[j].kind == GIT_MONITOR) && gen_prof.item[j].sw && gpn_on[j])
                other = 1;

            //The last one off: back to the generator mode
            if(!other)
            {
              gpn_on[k] = 1;
              gpn_monitors_off(it->group, 0xFF, 1);
            }

            gs_copy(gpn_msg, it->label, sizeof(gpn_msg));
            gs_copy(gpn_msg + gs_len(gpn_msg), " off", sizeof(gpn_msg) - gs_len(gpn_msg));
          }
        }
        break;
      }
    }

    gen_panel_redraw();
    return(1);
  }

  return(0);
}

//Live values: every second while the menu is open (switched on ones, or those without a switch)
static void gen_panel_tick(void)
{
  uint32 i, changed = 0, any = 0;

  if(!gen_ext || !gen_uses_host() || !gen_link_ok())
    return;

  for(i = 0; i < gen_prof.nitem; i++)
    if((gen_prof.item[i].kind == GIT_MONITOR) && (gpn_on[i] || !gen_prof.item[i].sw))
      any = 1;

  if(!any || ((timer0_get_ticks() - gpn_mon_time) < 1000))
    return;

  gpn_mon_time = timer0_get_ticks();

  for(i = 0; i < gen_prof.nitem; i++)
  {
    GENITEM    *it = &gen_prof.item[i];
    char        ans[48];
    int64       v;
    char        t[20];
    const char *k;

    if((it->kind != GIT_MONITOR) || !it->a[0] || (it->sw && !gpn_on[i]))
      continue;

    if(!gen_query(it->a, ans, sizeof(ans)))
    {
      gs_copy(t, "no answer", sizeof(t));
    }
    else if(!it->b[0] || !gen_parse_reply(it->b, ans, &v))
    {
      gs_copy(t, ans, sizeof(t));
    }
    else
    {
      for(k = it->b; *k && (*k != '{'); k++)
        ;

      if(*k == '{')
        k++;

      if(gs_prefix_nocase(k, "freq", 4))
      {
        make_freq_to_long_text(t, (v < 0) ? 0 : (uint32)v);
      }
      else if(gs_prefix_nocase(k, "ampl", 4) || gs_prefix_nocase(k, "offs", 4))
      {
        t[0] = '-';
        make_volt_to_long_text((v < 0) ? &t[1] : t, (uint32)((v < 0) ? -v : v));
      }
      else if(v < 0)
      {
        t[0] = '-';
        gen_put_u(&t[1], (uint32)(-v));
      }
      else
      {
        gen_put_u(t, (uint32)v);
      }
    }

    if(!gs_eq_nocase(t, gpn_val[i]))
    {
      gs_copy(gpn_val[i], t, sizeof(gpn_val[i]));
      changed = 1;
    }
  }

  if(changed)
    gen_panel_redraw();
}
