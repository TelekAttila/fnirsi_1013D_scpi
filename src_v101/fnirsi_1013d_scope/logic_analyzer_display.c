//----------------------------------------------------------------------------------------------------------------------------------
//v1.01j1: logic analyzer page, display part (from the one file logic_analyzer.c of i9 / j0). The page (main menu LA):
//buttons at the top, three info lines, the log / traces / inputs in the middle, the scroll box with zoom at the bottom,
//lists for the sample rate and the record length, the Decoder window. The FX2, the capture and the settings are in
//logic_analyzer.c (see logic_analyzer.h).
//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"
#include "logic_analyzer.h"
#include "usb_host.h"
#include "generator.h"        //glog_* (the log, \logic_log\)
#include "touchpanel.h"
#include "timer.h"
#include "display_lib.h"
#include "variables.h"
#include "fnirsi_1013d_scope.h"
#include "decoder.h"          //v1.01j6: scope_text_keyboard (Edit name in the List; decoder.c itself unchanged)
#include "ff.h"               //v1.01j6: Save / Load List

extern uint32 la_hex0x_addr;     //0x of the address (logic_analyzer.c)

//----------------------------------------------------------------------------------------------------------------------------------
//Screen layout

#define LA_BTN_Y        4
#define LA_BTN_H        34
#if 0 //v1.01k5: two lines (Dusan): result, then position / measurement (traces) or analyzer and settings
#define LA_INFO_Y       44              //three lines of font_0 (16 px)
#define LA_INFO_H       17
#define LA_LINE3_Y      (LA_INFO_Y + (2 * LA_INFO_H))
#define LA_AREA_Y       98              //traces / log / inputs
#define LA_AREA_H       348
#endif
#define LA_INFO_Y       44              //two lines of font_0 (16 px)
#define LA_INFO_H       17
#define LA_RES_Y        LA_INFO_Y                     //line 1: the result
#define LA_LINE3_Y      (LA_INFO_Y + LA_INFO_H)       //line 2: position / measurement (traces), else analyzer and settings
#define LA_AREA_Y       81              //traces / log / inputs
#define LA_AREA_H       365
#define LA_LABEL_W      60
#define LA_TRACE_X      62
#define LA_TRACE_W      734             //x 62 .. 795
#define LA_BAR_X        2               //scroll box as in the scope (scope_draw_grid)
#define LA_BAR_Y        452
#if 0 //v1.01l2: a T button before - / +
#define LA_BAR_W        726
#endif
#if 0 //v1.01l3: - T + each 6 px wider, T between - and + (Dusan)
#define LA_BAR_W        694             //v1.01l2
#define LA_TJ_X         700             //v1.01l2: T = the view to the trigger (zoom stays)
#endif
#define LA_BAR_W        680             //v1.01l3
#define LA_TJ_X         725             //v1.01l3: T = the view to the trigger (zoom stays), between - and +
#define LA_BAR_H        20
#define LA_ZOOM_Y       450
#define LA_ZOOM_H       26
#if 0 //v1.01l3
#define LA_ZOUT_X       734
#define LA_ZIN_X        768
#define LA_ZOOM_W       30
#endif
#define LA_ZOUT_X       687             //v1.01l3
#define LA_ZIN_X        763
#define LA_ZOOM_W       36

#define LA_LOG_ROWS     (LA_AREA_H / 16)
#define LA_LOG_COLS     98

//Buttons along the top
#if 0 //v1.01j2: Trigger instead of 8/16 ch (now in the rate list)
#define LA_B_DECODER    0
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
#endif
#if 0 //v1.01k5: Decoder between File and Table (Dusan)
#define LA_B_DECODER    0
#define LA_B_TRIGGER    1
#define LA_B_RATE       2
#define LA_B_SIZE       3
#define LA_B_INPUTS     4
#define LA_B_CAPTURE    5
#define LA_B_FILE       6               //v1.01j4: File (Save, Load, Speed test) instead of Speed test
#define LA_B_VIEW       7
#define LA_B_CLOSE      8
#define LA_BUTTONS      9

static const uint16 la_btn_x[LA_BUTTONS] = {   4,  72, 152, 268, 370, 446, 536, 636, 716 };
static const uint16 la_btn_w[LA_BUTTONS] = {  64,  76, 112,  98,  72,  86,  96,  76,  80 };
#endif
#if 0 //v1.01k7: Capture after the length, a button for each view (Inputs, Traces, Table), Decoder before File (Dusan)
#define LA_B_TRIGGER    0
#define LA_B_RATE       1
#define LA_B_SIZE       2
#define LA_B_INPUTS     3
#define LA_B_CAPTURE    4               //v1.01k5: Stop while capturing
#define LA_B_FILE       5
#define LA_B_DECODER    6               //v1.01k5: two lines, the protocol below
#define LA_B_VIEW       7
#define LA_B_CLOSE      8
#define LA_BUTTONS      9

static const uint16 la_btn_x[LA_BUTTONS] = {   4,  85, 202, 305, 382, 473, 554, 635, 716 };
static const uint16 la_btn_w[LA_BUTTONS] = {  76, 112,  98,  72,  86,  76,  76,  76,  80 };
#endif
#define LA_B_TRIGGER    0
#define LA_B_RATE       1               //v1.01k7: two lines (rate, channels)
#define LA_B_SIZE       2
#define LA_B_CAPTURE    3               //v1.01k5: Stop while capturing (k7: with the progress)
#define LA_B_INPUTS     4
#define LA_B_TRACES     5
#define LA_B_TABLE      6
#define LA_B_DECODER    7               //v1.01k5: two lines, the protocol below
#define LA_B_FILE       8
#define LA_B_CLOSE      9
#define LA_BUTTONS      10

#if 0 //v1.01k8: rate narrower, Capture wider (progress), More
static const uint16 la_btn_x[LA_BUTTONS] = {   4,  81, 192, 289, 374, 445, 516, 583, 660, 723 };
static const uint16 la_btn_w[LA_BUTTONS] = {  72, 106,  92,  80,  66,  66,  62,  72,  58,  72 };
#endif
static const uint16 la_btn_x[LA_BUTTONS] = {   4,  83, 172, 273, 370, 441, 512, 579, 656, 723 };
static const uint16 la_btn_w[LA_BUTTONS] = {  74,  84,  96,  92,  66,  66,  62,  72,  62,  72 };

//v1.01k7: colours of the view buttons (dark, the shown view light with a white frame)
#define LA_INP_F        0x00203C70
#define LA_INP_FON      0x003870D0
#define LA_TRC_F        0x00184818
#define LA_TRC_FON      0x00309830
#define LA_TAB_F        0x00503010
#define LA_TAB_FON      0x00A06020

static uint32 la_capturing = 0;         //v1.01k5: 1 = Capture shows Stop

//v1.01j2: cursors A / B (sample in the record, LA_NO_TRIG = off) and the channel for the pulse measurement
static uint32 la_cur_a  = LA_NO_TRIG;
static uint32 la_cur_b  = LA_NO_TRIG;
static uint32 la_meas_ch = 0;

#define LA_CUR_A_COLOR  0x0000E0E0
#define LA_CUR_B_COLOR  0x00FF60FF
#define LA_TRIG_COLOR   0x00FF8000

#define LA_VIEW_LOG     0
#define LA_VIEW_TRACES  1
#define LA_VIEW_INPUTS  2
#define LA_VIEW_TABLE   3               //v1.01j3: decoded data

#define LA_RATE_12M     21              //index of 12 MS/s in la_rates (the most for 16 channels)

static uint32 la_view    = LA_VIEW_LOG;
static uint32 la_first   = 0;           //first sample on the screen
static int32  la_zoom    = 6;           //>= 0: 2^zoom samples per pixel, < 0: 2^-zoom pixels per sample
static uint32 la_log_seq = 0;
static uint32 la_inp_tick = 0;

#if 0 //v1.01k5: the colours of each channel in the analyzer set (la_chc, logic_analyzer.c)
//Channel colours (resistor colour code, D0 white instead of black)
static const uint32 la_ch_color[8] =
{
  0x00FFFFFF, 0x00C06030, 0x00FF3030, 0x00FF9000, 0x00FFFF00, 0x0000E000, 0x004090FF, 0x00C070FF
};
#endif

extern DISPLAYDATA displaydata;

//----------------------------------------------------------------------------------------------------------------------------------
//Drawing helpers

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

//A button with a centred text in the given font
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

LA_NOINLINE static void la_button(uint32 x, uint32 y, uint32 w, uint32 h, const char *text, uint32 fill, uint32 textcolor)
{
  la_button_f(x, y, w, h, text, fill, textcolor, &font_3);
}

//Copy a part of the off screen buffer to the screen
LA_NOINLINE static void la_show(uint32 x, uint32 y, uint32 w, uint32 h)
{
  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(x, y, w, h);
  display_set_screen_buffer(displaybuffertmp);
}

//Channel name: the decoder signal when one is on it, else the pin name on the analyzer (Saleae clone CH1..CH8, CWAV USBee
//none, others PB0..PB7 / PD0..PD7)
LA_NOINLINE static void la_ch_name(uint32 ch, char *t)
{
  uint32 vid = la_dev ? la_dev->vid : 0;
  uint32 s   = la_signal_of_channel(ch);
  char  *p   = t;

  *p++ = 'D';
  p = la_catu(p, ch);

#if 0 //v1.01j5: D0 = CH0 (Dusan), the signal name or CHn
  if(s != LA_NONE)
  {
    p = la_cat(p, " ");
    p = la_cat(p, la_signal_name(la_proto, s));
  }
  else if(vid == 0x0925)
  {
    p = la_cat(p, " CH");
    p = la_catu(p, ch + 1);
  }
  else if(vid && (vid != 0x08A9))
  {
    p = la_cat(p, (ch < 8) ? " PB" : " PD");
    p = la_catu(p, ch & 7);
  }
#endif
  (void)vid;

  //v1.01k5: the decoder signal, else the user name (Inputs), else CHn
  if(s != LA_NONE)
  {
    p = la_cat(p, " ");
    p = la_cat(p, la_signal_name(la_proto, s));
  }
  else if(la_ch_user(ch)[0])
  {
    p = la_cat(p, " ");
    p = la_cat(p, la_ch_user(ch));
  }
  else
  {
    p = la_cat(p, " CH");
    p = la_catu(p, ch);
  }

  *p = 0;
}

//v1.01k5: a channel label in its colour; black: dark text on a light box
LA_NOINLINE static void la_ch_label(uint32 x, uint32 y, uint32 ch, const char *t)
{
  if(la_ch_black(ch))
  {
    display_set_fg_color(0x00C8C8C8);
#if 0 //v1.01k6: around the letters (rows 3 .. height - 3 of font_2 / font_3), the same gap above and below
    display_fill_rounded_rect(x - 2, y - 1, la_text_w(t) + 3, displaydata.font->height + 1, 2);
#endif
#if 0 //v1.01l0: 4 px higher, the letters in the middle (Dusan)
    display_fill_rounded_rect(x - 3, y + 1, la_text_w(t) + 5, displaydata.font->height - 2, 2);
#endif
    display_fill_rounded_rect(x - 3, y - 1, la_text_w(t) + 5, displaydata.font->height + 2, 2);
    display_set_fg_color(BLACK_COLOR);
  }
  else
    display_set_fg_color(la_chc(ch));

  display_text(x, y, (int8 *)t);
}

//v1.01k5: shown rows: the channels up to la_disp_channels without the hidden ones; row of a channel (LA_NONE hidden)
static uint8  la_row_ch[16];
static uint8  la_ch_row[16];
static uint32 la_nrows = 0;

static uint32 la_disp_channels(void);

LA_NOINLINE static uint32 la_rows_make(void)
{
  uint32 ch, n = la_disp_channels(), set = la_set_now();

  la_nrows = 0;

  for(ch = 0; ch < 16; ch++)
  {
    la_ch_row[ch] = LA_NONE;

    if((ch < n) && !la_ch_hide[set][ch])
    {
      la_ch_row[ch] = la_nrows;
      la_row_ch[la_nrows++] = ch;
    }
  }

  //All hidden: show them anyway
  if(!la_nrows)
  {
    for(ch = 0; ch < n; ch++)
    {
      la_ch_row[ch] = ch;
      la_row_ch[la_nrows++] = ch;
    }
  }

  return(la_nrows);
}

//v1.01j5: the full name "D3  CH3  PB3" (D8 .. D15: PD0 .. PD7), the FX2 pin on every analyzer
static void la_ch_fullname(uint32 ch, char *t)
{
  char *p = t;

  *p++ = 'D';
  p = la_catu(p, ch);
  p = la_cat(p, "  CH");
  p = la_catu(p, ch);
  p = la_cat(p, (ch < 8) ? "  PB" : "  PD");
  la_catu(p, ch & 7);
}

//Channels the analyzer has
static uint32 la_dev_channels(void)
{
  return((!la_dev || la_dev->wide) ? 16 : 8);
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

//Record length in bytes of the setting
static uint32 la_size_bytes(uint32 i)
{
  return(la_sizes[i] * (la_wide ? 2 : 1));
}

//Settings that do not fit together after a change (16 channels: at most 12 MS/s, the length in the buffer)
static void la_fix_settings(void)
{
  if(la_wide && (la_rate_i > LA_RATE_12M))
    la_rate_i = LA_RATE_12M;

  while(la_size_i && (la_size_bytes(la_size_i) > la_buf_size))
    la_size_i--;
}

//v1.01j5: the Trigger button in two lines: "D3 CH3" / "rise", "Pattern" / "D0..", "Trigger" / "off"
static void la_trig_lines(char *l1, char *l2)
{
  char *p;

  if(la_trig_mode == LA_TRIG_OFF)
  {
    la_cat(l1, "Trigger");
    la_cat(l2, "off");
    return;
  }

  if(la_trig_mode == LA_TRIG_PATTERN)
  {
    uint32 i, n = 0;

    la_cat(l1, "Pattern");
    p = l2;

    //v1.01l2: one channel "D3=1", more "3 ch" (the coloured dots of the channels are drawn by la_draw_buttons), the
    //text went past the button (Dusan)
    for(i = 0; i < 16; i++)
      if(la_trig_mask & (1 << i))
        n++;

    if(n > 1)
    {
      la_cat(la_catu(l2, n), " ch");
      return;
    }

    n = 0;

    //The channels that count (first ones)
    for(i = 0; (i < 16) && (n < 4); i++)
    {
      if(la_trig_mask & (1 << i))
      {
        *p++ = 'D';
        p = la_catu(p, i);
        *p++ = '=';
        *p++ = (la_trig_value & (1 << i)) ? '1' : '0';
        *p++ = ' ';
        n++;
      }
    }

    *p = 0;
    return;
  }

  *l1 = 'D';
  p = la_catu(l1 + 1, la_trig_ch);
  p = la_cat(p, " CH");
  la_catu(p, la_trig_ch);
  la_cat(l2, (la_trig_edge == LA_EDGE_RISE) ? "rise" : (la_trig_edge == LA_EDGE_FALL) ? "fall" : "both");
}

//v1.01j2: text of the Trigger button: "Trig off", "D1 rise", "D1 fall", "D1 both", "Pattern"
static void la_trig_label(char *t)
{
  char *p;

  if(la_trig_mode == LA_TRIG_OFF)
  {
    la_cat(t, "Trig off");
    return;
  }

  if(la_trig_mode == LA_TRIG_PATTERN)
  {
    la_cat(t, "Pattern");
    return;
  }

  *t = 'D';
  p = la_catu(t + 1, la_trig_ch);
  la_cat(p, (la_trig_edge == LA_EDGE_RISE) ? " rise" : (la_trig_edge == LA_EDGE_FALL) ? " fall" : " both");
}

//v1.01j2: channels shown: those of the record, but 8 when 8 channels are chosen (j1 showed 16 after the switch)
static uint32 la_disp_channels(void)
{
#if 0 //v1.01j3: as chosen at once (Dusan: 16 chosen showed 8); the rows the record does not have are grey
  return((la_got_wide && la_wide) ? 16 : 8);
#endif
#if 0 //v1.01j5: at most the shown channels (1..16, 0 all)
  return(la_wide ? 16 : 8);
#endif
  uint32 n = la_wide ? 16 : 8;

  if(la_show_n && (la_show_n < n))
    n = la_show_n;

  return(n);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Parts of the page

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
#if 0 //v1.01k5: two lines (drawn below)
      case LA_B_DECODER: label = "Decoder"; fill = 0x00402060; break;
#endif
      case LA_B_DECODER: label = ""; fill = 0x00402060; break;
#if 0 //v1.01j2: Trigger, the rate with the channels, 8/16 ch in the rate list
      case LA_B_RATE:    la_cat_rate(t, la_rates[la_rate_i]); break;
      case LA_B_SIZE:    la_cat(la_cat_count(t, la_sizes[la_size_i]), " smp"); break;
      case LA_B_CH:      label = la_wide ? "16 ch" : "8 ch"; if(!la_dev || !la_dev->wide) tc = 0x00808080; break;
#endif
#if 0 //v1.01j5: two lines (drawn below)
      case LA_B_TRIGGER: la_trig_label(t); fill = (la_trig_mode != LA_TRIG_OFF) ? 0x00704000 : 0x00303030; break;
#endif
      case LA_B_TRIGGER: label = ""; fill = (la_trig_mode != LA_TRIG_OFF) ? 0x00704000 : 0x00303030; break;
#if 0 //v1.01k7: two lines (drawn below)
      case LA_B_RATE:    la_cat(la_cat_rate(t, la_rates[la_rate_i]), la_wide ? " 16ch" : " 8ch"); break;
#endif
      case LA_B_RATE:    label = ""; break;
#if 0 //v1.01j4: two lines: samples and time (drawn below)
      case LA_B_SIZE:    la_cat(la_cat_count(t, la_sizes[la_size_i]), " smp"); break;
#endif
      case LA_B_SIZE:    label = ""; fill = 0x00004848; break;     //v1.01j5: teal (Record length)
#if 0 //v1.01k7: the view buttons in their colours
      case LA_B_INPUTS:  label = "Inputs"; fill = (la_view == LA_VIEW_INPUTS) ? 0x00004080 : 0x00303030; break;
#endif
      case LA_B_INPUTS:  label = "Inputs"; fill = (la_view == LA_VIEW_INPUTS) ? LA_INP_FON : LA_INP_F; break;
      case LA_B_TRACES:  label = "Traces"; fill = (la_view == LA_VIEW_TRACES) ? LA_TRC_FON : LA_TRC_F; break;
      case LA_B_TABLE:   label = "Table";  fill = LA_TAB_F; break;
#if 0 //v1.01k5: Stop while capturing
      case LA_B_CAPTURE: label = "Capture"; fill = 0x00006000; break;
#endif
      case LA_B_CAPTURE: label = la_capturing ? "Stop" : "Capture"; fill = la_capturing ? 0x00A00000 : 0x00006000; break;
#if 0 //v1.01j4: File
      case LA_B_SPEED:   label = "Speed test"; fill = 0x00704000; break;
#endif
#if 0 //v1.01k8: More (Dusan)
      case LA_B_FILE:    label = "File"; fill = 0x00704000; break;
#endif
      case LA_B_FILE:    label = "More"; fill = 0x00704000; break;
#if 0 //v1.01j3: Traces -> Table -> Log
      case LA_B_VIEW:    label = (la_view == LA_VIEW_TRACES) ? "Log" : "Traces"; break;
#endif
#if 0 //v1.01j5
      case LA_B_VIEW:    label = (la_view == LA_VIEW_TRACES) ? "Table" : (la_view == LA_VIEW_TABLE) ? "Log" : "Traces"; break;
#endif
#if 0 //v1.01k7: Traces and Table buttons
      case LA_B_VIEW:    label = (la_view == LA_VIEW_TRACES) ? "Table" : "Traces"; break;
#endif
#if 0 //v1.01k8: EXIT (Dusan)
      default:           label = "Close"; fill = 0x00505050; break;
#endif
      default:           label = "EXIT"; fill = 0x00505050; break;
    }

    if(i == pressed)
    {
      fill = 0x00CCCCCC;
      tc   = BLACK_COLOR;
    }

    la_button(la_btn_x[i], LA_BTN_Y, la_btn_w[i], LA_BTN_H, label, fill, tc);

    //v1.01k7: the shown view framed white
    if((i != pressed) && (((i == LA_B_INPUTS) && (la_view == LA_VIEW_INPUTS)) || ((i == LA_B_TRACES) && (la_view == LA_VIEW_TRACES))))
    {
      display_set_fg_color(WHITE_COLOR);
      display_draw_rounded_rect(la_btn_x[i], LA_BTN_Y, la_btn_w[i], LA_BTN_H, 3);
    }

    //v1.01k7: rate and channels in two lines
    if(i == LA_B_RATE)
    {
      char t2[12];

      la_cat_rate(t, la_rates[la_rate_i]);
      la_cat(t2, la_wide ? "16 ch" : "8 ch");
      display_set_font(&font_2);
      display_set_fg_color(tc);
      display_text(la_btn_x[i] + ((la_btn_w[i] - la_text_w(t)) / 2), LA_BTN_Y + 3, (int8 *)t);
      display_set_fg_color((i == pressed) ? tc : la_wide ? 0x00C080FF : 0x0060A0FF);
      display_text(la_btn_x[i] + ((la_btn_w[i] - la_text_w(t2)) / 2), LA_BTN_Y + 18, (int8 *)t2);
    }

    //v1.01j5: Trigger in two lines, centred
    if(i == LA_B_TRIGGER)
    {
      char l1[24], l2[24];

      l1[0] = 0;
      l2[0] = 0;
      la_trig_lines(l1, l2);
      display_set_font(&font_2);
      display_set_fg_color(tc);
      display_text(la_btn_x[i] + ((la_btn_w[i] > la_text_w(l1)) ? ((la_btn_w[i] - la_text_w(l1)) / 2) : 0), LA_BTN_Y + 3, (int8 *)l1);
#if 0 //v1.01l2: Pattern of more channels: "3 ch" and the dots in the colours of the channels
      display_text(la_btn_x[i] + ((la_btn_w[i] > la_text_w(l2)) ? ((la_btn_w[i] - la_text_w(l2)) / 2) : 0), LA_BTN_Y + 18, (int8 *)l2);
#endif
      {
        uint32 k, nd = 0, tw = la_text_w(l2), dw, x0;

        if(la_trig_mode == LA_TRIG_PATTERN)     //"N ch" when more than one channel counts
        {
          for(k = 0; k < 16; k++)
            if(la_trig_mask & (1 << k))
              nd++;
        }

        if(nd < 2)
          nd = 0;

        //Dots 5 px every 6 px as many as fit after the text (button 74 px: up to 7)
        while(nd && ((tw + 4 + (nd * 6)) > (la_btn_w[i] - 6)))
          nd--;

        dw = nd ? (4 + (nd * 6)) : 0;
        x0 = la_btn_x[i] + ((la_btn_w[i] > (tw + dw)) ? ((la_btn_w[i] - (tw + dw)) / 2) : 0);
        display_text(x0, LA_BTN_Y + 18, (int8 *)l2);
        x0 += tw + 4;

        for(k = 0; (k < 16) && nd; k++)
        {
          if(la_trig_mask & (1 << k))
          {
            display_set_fg_color(la_ch_black(k) ? 0x00C8C8C8 : la_chc(k));     //black: light as its label box
            display_fill_rect(x0, LA_BTN_Y + 24, 4, 4);
            x0 += 6;
            nd--;
          }
        }
      }
    }

    //v1.01k5: Decoder and the protocol (grey when decoding is off)
    if(i == LA_B_DECODER)
    {
      const char *l2 = la_proto_name(la_proto);

      display_set_font(&font_2);
      display_set_fg_color(tc);
      display_text(la_btn_x[i] + ((la_btn_w[i] - la_text_w("Decoder")) / 2), LA_BTN_Y + 3, (int8 *)"Decoder");
      display_set_fg_color((i == pressed) ? tc : la_dec_on ? la_proto_color(la_proto) : 0x00808080);
      display_text(la_btn_x[i] + ((la_btn_w[i] > la_text_w(l2)) ? ((la_btn_w[i] - la_text_w(l2)) / 2) : 0), LA_BTN_Y + 18, (int8 *)l2);
    }

    //v1.01j4: record length in two lines, centred: samples, time at the rate
    if(i == LA_B_SIZE)
    {
      char t2[20];

      la_cat(la_cat_count(t, la_sizes[la_size_i]), " smp");
      la_cat_time(t2, (float)la_sizes[la_size_i] / (float)la_rates[la_rate_i]);
      display_set_font(&font_2);
      display_set_fg_color(tc);
      display_text(la_btn_x[i] + ((la_btn_w[i] - la_text_w(t)) / 2), LA_BTN_Y + 3, (int8 *)t);
      display_text(la_btn_x[i] + ((la_btn_w[i] - la_text_w(t2)) / 2), LA_BTN_Y + 18, (int8 *)t2);
    }
  }
}

#if 0 //v1.01k5: two lines: result + analyzer in short, settings (or position in the traces)
LA_NOINLINE static void la_draw_info(void)
{
  char   t[120], *p;
  uint32 state = usb_host_state();
  uint32 bytes = la_size_bytes(la_size_i);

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
#if 0 //v1.01j2: exact number of samples, the time at the rate, trigger
  p = la_cat(t, "Rate ");
  p = la_cat_rate(p, la_rates[la_rate_i]);
  p = la_cat(p, "  Length ");
  p = la_cat_count(p, la_sizes[la_size_i]);
  p = la_cat(p, " samples = ");
  p = la_catu(p, bytes / 1024);
  p = la_cat(p, " KB, ");
  p = la_cat_time(p, (float)la_sizes[la_size_i] / (float)la_rates[la_rate_i]);
  p = la_cat(p, "  ");
  p = la_catu(p, la_wide ? 16 : 8);
  p = la_cat(p, " ch  Decoder ");
  p = la_cat(p, la_proto_name(la_proto));
  p = la_cat(p, "  Buffer ");
  p = la_catu(p, la_buf_size / (1024 * 1024));
  p = la_cat(p, " MB");
#endif
  p = la_cat(t, "");
  p = la_cat_rate(p, la_rates[la_rate_i]);
  p = la_cat(p, ", ");
  p = la_catu(p, la_wide ? 16 : 8);
  p = la_cat(p, " ch, ");
  p = la_cat_count(p, la_sizes[la_size_i]);
  p = la_cat(p, " = ");
  p = la_catu(p, la_sizes[la_size_i]);
  p = la_cat(p, " samples (");
  p = la_catu(p, bytes / 1024);
  p = la_cat(p, " KB) = ");
  p = la_cat_time(p, (float)la_sizes[la_size_i] / (float)la_rates[la_rate_i]);
  p = la_cat(p, ", trigger ");
  la_trig_label(p);
  p += la_len(p);

  if(la_trig_mode != LA_TRIG_OFF)
  {
    p = la_cat(p, " pre ");
    p = la_catu(p, la_trig_pres[la_trig_pre_i]);
    p = la_cat(p, "%");
  }

  p = la_cat(p, ", decoder ");
  p = la_cat(p, la_proto_name(la_proto));
  display_set_fg_color(WHITE_COLOR);
  display_text(4, LA_INFO_Y + LA_INFO_H, (int8 *)t);

  //Line 3: the last result
  display_set_fg_color(la_result_color);
  display_text(4, LA_LINE3_Y, (int8 *)la_result);

  display_set_fg_color(0x00404040);
  display_draw_horz_line(LA_AREA_Y - 3, 0, 799);
}
#endif
//v1.01l3: the analyzer at the right of line 1: its name from the detection while it is connected, "No analyzer" grey
//without one (Dusan); returns the width in pixels (font_0, 8 px per character)
LA_NOINLINE static uint32 la_an_text(char *a, uint32 *col)
{
  uint32 state = usb_host_state();
  uint32 acol = 0x00A0A0A0;
  char  *p = a;

  *p = 0;

  if(la_dev)
  {
    p = la_cat(p, la_dev->name);
    p = la_cat(p, la_dev->wide ? " 16ch" : " 8ch");
    p = la_cat(p, usb_host_high_speed() ? " HS" : " FULL SPEED");

    if(la_fw_ok)
      acol = GREEN_COLOR;
    else
    {
      p = la_cat(p, la_fw_wait ? " loading fw" : " no fw");
      acol = ORANGE_COLOR;
    }
  }
  else if(state == UH_STATE_READY)
  {
    p = la_cat(p, "not an FX2 analyzer");
    acol = ORANGE_COLOR;
  }
  else if(state == UH_STATE_ERROR)
  {
    p = la_cat(p, "USB error: plug in again");
    acol = RED_COLOR;
  }
  else
    p = la_cat(p, "No analyzer");

  *col = acol;
  return(la_len(a) * 8);
}

//v1.01l3: line 1 into the off screen buffer: the text (cut before the analyzer, so it never covers it) and the analyzer
LA_NOINLINE static void la_res_line(const char *text, uint32 color)
{
  char   a[48], t[100];
  uint32 acol, aw = la_an_text(a, &acol), max, i;

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_RES_Y, 799, 16);
  display_set_font(&font_0);

  max = (796 - aw - 16 - 4) / 8;

  if(max > 99)
    max = 99;

  for(i = 0; (i < max) && text[i]; i++)
    t[i] = text[i];

  t[i] = 0;

  display_set_fg_color(color);
  display_text(4, LA_RES_Y, (int8 *)t);
  display_set_fg_color(acol);
  display_text(796 - aw, LA_RES_Y, (int8 *)a);
}

#if 0 //v1.01l3: line 1 by la_res_line (the analyzer always at the right)
LA_NOINLINE static void la_draw_info(void)
{
  char   t[120], a[48], *p;
  uint32 state = usb_host_state();
  uint32 acol, aw;

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_INFO_Y, 799, (2 * LA_INFO_H) + 1);
  display_set_font(&font_0);

  //The analyzer in short (the whole text is in the head of the log)
  p = a;

  if(la_dev)
  {
    uint32 vp = usb_host_vidpid();

#if 0 //v1.01l0: the name as in Supported analyzers (Dusan); VID:PID and fx2lafw in the head of the log
    p = la_cathex(p, vp >> 16, 4);
    p = la_cat(p, ":");
    p = la_cathex(p, vp & 0xFFFF, 4);
    p = la_cat(p, la_dev->wide ? " 16ch" : " 8ch");
    p = la_cat(p, usb_host_high_speed() ? " HS" : " FULL SPEED");

    if(la_fw_ok)
    {
      p = la_cat(p, " fx2lafw ");
      p = la_catu(p, la_fw_major);
      p = la_cat(p, ".");
      p = la_catu(p, la_fw_minor);
      acol = GREEN_COLOR;
    }
#endif
    (void)vp;
    p = la_cat(p, la_dev->name);
    p = la_cat(p, la_dev->wide ? " 16ch" : " 8ch");
    p = la_cat(p, usb_host_high_speed() ? " HS" : " FULL SPEED");

    if(la_fw_ok)
      acol = GREEN_COLOR;
    else
    {
      p = la_cat(p, la_fw_wait ? " loading fw" : " no fw");
      acol = ORANGE_COLOR;
    }
  }
  else if(state == UH_STATE_READY)
  {
    p = la_cat(p, "not an FX2 analyzer");
    acol = ORANGE_COLOR;
  }
  else if(state == UH_STATE_ERROR)
  {
    p = la_cat(p, "USB error: plug in again");
    acol = RED_COLOR;
  }
  else
  {
    p = la_cat(p, "no analyzer");
    acol = 0x00A0A0A0;
  }

  aw = la_len(a) * 8;

  //Line 1: the result, the analyzer at the right when there is room
  display_set_fg_color(la_result_color);
  display_text(4, LA_RES_Y, (int8 *)la_result);

  if((4 + (la_len(la_result) * 8) + 16) <= (796 - aw))
  {
    display_set_fg_color(acol);
    display_text(796 - aw, LA_RES_Y, (int8 *)a);
  }

  //Line 2: the settings (the traces show the position / measurement there, la_view_text)
  if((la_view != LA_VIEW_TRACES) || !la_got_bytes)
  {
    p = la_cat_rate(t, la_rates[la_rate_i]);
    p = la_cat(p, ", ");
    p = la_catu(p, la_wide ? 16 : 8);
    p = la_cat(p, " ch, ");
    p = la_cat_count(p, la_sizes[la_size_i]);
    p = la_cat(p, " = ");
    p = la_cat_time(p, (float)la_sizes[la_size_i] / (float)la_rates[la_rate_i]);
    p = la_cat(p, ", trigger ");
    la_trig_label(p);
    p += la_len(p);

    if(la_trig_mode != LA_TRIG_OFF)
    {
      p = la_cat(p, " pre ");
      p = la_catu(p, la_trig_pres[la_trig_pre_i]);
      p = la_cat(p, "% wait ");

      if(la_trig_waits[la_trig_wait_i])
      {
        p = la_catu(p, la_trig_waits[la_trig_wait_i]);
        p = la_cat(p, " s");
      }
      else
        p = la_cat(p, "until Stop");

      if(la_repeat)
        p = la_cat(p, " Repeat");
    }
    else if(la_delays[la_delay_i])
    {
      p = la_cat(p, ", delay ");
      p = la_catu(p, la_delays[la_delay_i]);
      p = la_cat(p, " s");
    }

    p = la_cat(p, ", decoder ");
    p = la_cat(p, la_dec_on ? la_proto_name(la_proto) : "off");
    display_set_fg_color(0x00A0A0A0);
    display_text(4, LA_LINE3_Y, (int8 *)t);
  }

  display_set_fg_color(0x00404040);
  display_draw_horz_line(LA_AREA_Y - 3, 0, 799);
}

#endif
LA_NOINLINE static void la_draw_info(void)
{
  char   t[120], *p;     //v1.01l3

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_INFO_Y, 799, (2 * LA_INFO_H) + 1);
  display_set_font(&font_0);

  //v1.01l3: line 1: the result, the analyzer at the right
  la_res_line(la_result, la_result_color);
  display_set_font(&font_0);

  //Line 2: the settings (the traces show the position / measurement there, la_view_text)
  if((la_view != LA_VIEW_TRACES) || !la_got_bytes)
  {
    p = la_cat_rate(t, la_rates[la_rate_i]);
    p = la_cat(p, ", ");
    p = la_catu(p, la_wide ? 16 : 8);
    p = la_cat(p, " ch, ");
    p = la_cat_count(p, la_sizes[la_size_i]);
    p = la_cat(p, " = ");
    p = la_cat_time(p, (float)la_sizes[la_size_i] / (float)la_rates[la_rate_i]);
    p = la_cat(p, ", trigger ");
    la_trig_label(p);
    p += la_len(p);

    if(la_trig_mode != LA_TRIG_OFF)
    {
      p = la_cat(p, " pre ");
      p = la_catu(p, la_trig_pres[la_trig_pre_i]);
      p = la_cat(p, "% wait ");

      if(la_trig_waits[la_trig_wait_i])
      {
        p = la_catu(p, la_trig_waits[la_trig_wait_i]);
        p = la_cat(p, " s");
      }
      else
        p = la_cat(p, "until Stop");

      if(la_repeat)
        p = la_cat(p, " Repeat");
    }
    else if(la_delays[la_delay_i])
    {
      p = la_cat(p, ", delay ");
      p = la_catu(p, la_delays[la_delay_i]);
      p = la_cat(p, " s");
    }

    p = la_cat(p, ", decoder ");
    p = la_cat(p, la_dec_on ? la_proto_name(la_proto) : "off");
    display_set_fg_color(0x00A0A0A0);
    display_text(4, LA_LINE3_Y, (int8 *)t);
  }

  display_set_fg_color(0x00404040);
  display_draw_horz_line(LA_AREA_Y - 3, 0, 799);
}

//v1.01j6: log position: lines back from the newest, characters from the left
static uint32 la_log_back = 0;
static uint32 la_log_left = 0;

//The log (file \logic_log\logic_log_NNN.txt)
#if 0 //v1.01k5: own window with a head, left / right limited (new below)
LA_NOINLINE static void la_draw_log(void)
{
  char   part[LA_LOG_COLS + 1];
  uint32 i, k, n = 0;
  const char *l;

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_AREA_Y, 799, LA_AREA_H);
  display_set_font(&font_0);

#if 0 //v1.01j6: moved up / down (la_log_back) and left / right (la_log_left)
  //How many lines (the newest at the bottom)
  while((n < LA_LOG_ROWS) && glog_get_line(n))
    n++;
#endif
  while((n < LA_LOG_ROWS) && glog_get_line(n + la_log_back))
    n++;

  //Nothing so far back: back to the newest
  if(!n && la_log_back)
  {
    la_log_back = 0;

    while((n < LA_LOG_ROWS) && glog_get_line(n))
      n++;
  }

  for(i = 0; i < n; i++)
  {
#if 0 //v1.01j6
    l = glog_get_line(n - 1 - i);

    for(k = 0; (k < LA_LOG_COLS) && l[k]; k++)
      part[k] = l[k];
#endif
    l = glog_get_line(n - 1 - i + la_log_back);

    for(k = 0; (k < LA_LOG_COLS) && (k + la_log_left < la_len(l)); k++)
      part[k] = l[k + la_log_left];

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
#endif
//v1.01k5: the log in its own window with a rounded frame: a head (analyzer, VID:PID, firmware, channels of the decoder,
//user names), the lines below; left / right only up to the end of the longest shown line
#define LA_LOGW_X       4
#define LA_LOGW_HEAD    38              //two head lines + a line
#if 0 //v1.01k7: the log window down to the bottom (no scroll box)
#define LA_LOGW_ROWS    ((LA_AREA_H - LA_LOGW_HEAD - 6) / 16)
#endif
#define LA_LOGW_H       (479 - LA_AREA_Y)
#define LA_LOGW_ROWS    ((LA_LOGW_H - LA_LOGW_HEAD - 6) / 16)
#define LA_LOGW_COLS    96

static uint32 la_log_maxleft = 0;       //farthest left / right shift for the shown lines
static uint32 la_log_maxback = 0;       //v1.01k7: farthest back: the oldest line at the top of a full window

//v1.01k8: All / Short in the log: Short leaves out the technical lines (USB enumeration, CTRL, firmware upload), errors stay
#define LA_LOG_MAX      600
#if 0 //v1.01k9: narrower buttons at the right edge
#define LA_LOGW_HCOLS   78              //head lines up to the buttons
#define LA_LOGW_BX      640             //x of the All / Short and Clear buttons
#endif
#define LA_LOGW_HCOLS   82              //head lines up to the buttons
#define LA_LOGW_BX      676             //x of the All / Short and Clear buttons (54 + 4 + 54, up to x 788)

static uint32 la_log_short = 0;
static uint16 la_log_idx[LA_LOG_MAX];
static uint32 la_log_n = 0;

static uint32 la_starts(const char *l, const char *s)
{
  while(*s)
  {
    if(*l++ != *s++)
      return(0);
  }

  return(1);
}

LA_NOINLINE static uint32 la_log_tech(const char *l)
{
  static const char *const tech[] =
  {
    "CTRL", "INTUSB", "Device", "Speed ", "READY", "Line ", "RX ", "TX ", "USB Host", "Upload ", "Firmware loaded",
    "CPU start", "FX2 without", "fx2lafw OK", "fx2lafw still", "Note:", "Logic analyzer page", "D0:", 0
  };
  uint32 k;

  //Errors always
  for(k = 0; l[k]; k++)
  {
    if(((l[k] == 'E') && (l[k + 1] == 'R') && (l[k + 2] == 'R')) || ((l[k] == 'F') && (l[k + 1] == 'A') && (l[k + 2] == 'I')))
      return(0);
  }

  //After the time (10 characters)
  if(la_len(l) <= 10)
    return(0);

  for(k = 0; tech[k]; k++)
  {
    if(la_starts(l + 10, tech[k]))
      return(1);
  }

  return(0);
}

LA_NOINLINE static void la_draw_log(void)
{
  char   part[LA_LOGW_COLS + 1], t[120], *p;
  uint32 i, k, n = 0, len, maxl = 0, ch, any;
  uint32 y0 = LA_AREA_Y + LA_LOGW_HEAD + 2;
  const char *l;

  display_set_fg_color(BLACK_COLOR);
#if 0 //v1.01k7: down to the bottom
  display_fill_rect(0, LA_AREA_Y, 799, LA_AREA_H);
  display_set_fg_color(0x00606060);
  display_draw_rounded_rect(LA_LOGW_X, LA_AREA_Y + 1, 791, LA_AREA_H - 3, 6);
#endif
  display_fill_rect(0, LA_AREA_Y, 799, LA_LOGW_H);
  display_set_fg_color(0x00606060);
  display_draw_rounded_rect(LA_LOGW_X, LA_AREA_Y + 1, 791, LA_LOGW_H - 3, 6);
  display_set_font(&font_0);

  //Head line 1: the analyzer
  p = t;

  if(la_dev)
  {
    uint32 vp = usb_host_vidpid();

    p = la_cat(p, la_dev->name);
    p = la_cat(p, la_dev->wide ? ", 16 ch, " : ", 8 ch, ");
    p = la_cathex(p, vp >> 16, 4);
    p = la_cat(p, ":");
    p = la_cathex(p, vp & 0xFFFF, 4);
    p = la_cat(p, usb_host_high_speed() ? ", high speed" : ", FULL SPEED");

    if(la_fw_ok)
    {
      p = la_cat(p, ", fx2lafw ");
      p = la_catu(p, la_fw_major);
      p = la_cat(p, ".");
      p = la_catu(p, la_fw_minor);
      p = la_cat(p, (la_revid == 1) ? ", FX2LP, " : ", FX2, ");
      p = la_cat(p, la_dev->fw);
      display_set_fg_color(GREEN_COLOR);
    }
    else
    {
      p = la_cat(p, la_fw_wait ? ", loading the firmware ..." : ", no firmware");
      display_set_fg_color(ORANGE_COLOR);
    }
  }
  else
  {
    p = la_cat(p, "No analyzer: connect it with the OTG Y cable with 5 V");
    display_set_fg_color(0x00A0A0A0);
  }

  t[LA_LOGW_HCOLS] = 0;     //v1.01k8: All / Short and Clear at the right
  display_text(12, LA_AREA_Y + 4, (int8 *)t);

  //Head line 2: the channels of the decoder, then the user names
  p = la_cat(t, "Decoder ");
  p = la_cat(p, la_proto_name(la_proto));
  p = la_cat(p, la_dec_on ? ":" : " (off):");

  for(k = 0; k < la_proto_signals(la_proto); k++)
  {
    if(la_map[la_proto][k] < 16)
    {
      p = la_cat(p, " D");
      p = la_catu(p, la_map[la_proto][k]);
      p = la_cat(p, " ");
      p = la_cat(p, la_signal_name(la_proto, k));
    }
  }

  any = 0;

  for(ch = 0; (ch < la_dev_channels()) && ((p - t) < 100); ch++)
  {
    if(la_ch_user(ch)[0] && (la_signal_of_channel(ch) == LA_NONE))
    {
      p = la_cat(p, any ? ", D" : "   names: D");
      p = la_catu(p, ch);
      p = la_cat(p, " ");
      p = la_cat(p, la_ch_user(ch));
      any = 1;
    }
  }

  t[LA_LOGW_HCOLS] = 0;     //v1.01k8: All / Short and Clear at the right
  display_set_fg_color(la_dec_on ? la_proto_color(la_proto) : 0x00A0A0A0);
  display_text(12, LA_AREA_Y + 21, (int8 *)t);

  display_set_fg_color(0x00404040);
  display_draw_horz_line(LA_AREA_Y + LA_LOGW_HEAD, LA_LOGW_X + 4, 791);

#if 0 //v1.01k8: All / Short (an index of the shown lines), up to 600 lines
  //v1.01k7: not further back than the oldest line at the top of a full window (k5/k6 went 190 back: the lines vanished)
  for(k = 0; (k < 200) && glog_get_line(k); k++)
    ;

  la_log_maxback = (k > LA_LOGW_ROWS) ? (k - LA_LOGW_ROWS) : 0;

  if(la_log_back > la_log_maxback)
    la_log_back = la_log_maxback;

  //The lines (the newest at the bottom)
  while((n < LA_LOGW_ROWS) && glog_get_line(n + la_log_back))
    n++;

  //Nothing so far back: back to the newest
  if(!n && la_log_back)
  {
    la_log_back = 0;

    while((n < LA_LOGW_ROWS) && glog_get_line(n))
      n++;
  }

  for(i = 0; i < n; i++)
  {
    l   = glog_get_line(n - 1 - i + la_log_back);
#endif
  //v1.01k8: All / Short, Clear
  la_button_f(LA_LOGW_BX, LA_AREA_Y + 5, 54, 28, la_log_short ? "Short" : "All", la_log_short ? 0x00704000 : 0x00303030, WHITE_COLOR, &font_2);     //v1.01k9: 54 px
  la_button_f(LA_LOGW_BX + 58, LA_AREA_Y + 5, 54, 28, "Clear", 0x00303030, WHITE_COLOR, &font_2);
  display_set_font(&font_0);

  //v1.01k8: the lines to show (Short: without the technical ones) as the index from the newest; not further back than
  //the oldest at the top of a full window
  la_log_n = 0;

  for(k = 0; (k < LA_LOG_MAX) && ((l = glog_get_line(k)) != 0); k++)
  {
    if(!la_log_short || !la_log_tech(l))
      la_log_idx[la_log_n++] = k;
  }

  la_log_maxback = (la_log_n > LA_LOGW_ROWS) ? (la_log_n - LA_LOGW_ROWS) : 0;

  if(la_log_back > la_log_maxback)
    la_log_back = la_log_maxback;

  n = la_log_n - la_log_back;

  if(n > LA_LOGW_ROWS)
    n = LA_LOGW_ROWS;

  for(i = 0; i < n; i++)
  {
    l   = glog_get_line(la_log_idx[n - 1 - i + la_log_back]);
    len = la_len(l);

    if(len > maxl)
      maxl = len;

    for(k = 0; (k < LA_LOGW_COLS) && ((k + la_log_left) < len); k++)
      part[k] = l[k + la_log_left];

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

    display_text(12, y0 + (i * 16), (int8 *)part);
  }

  la_log_maxleft = (maxl > LA_LOGW_COLS) ? (maxl - LA_LOGW_COLS) : 0;
}

//Column values of the traces: OR, AND, last sample of the samples in each pixel column, bits changing to the column
static uint16 la_col_or[LA_TRACE_W];
static uint16 la_col_and[LA_TRACE_W];
static uint16 la_col_edge[LA_TRACE_W];

LA_NOINLINE static uint32 la_columns(void)
{
  uint32 total = la_samples();
  uint32 c, s, e, o, a, prev = 0, n = 0;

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

    //From the summaries (a few reads per column also at 65536 samples per pixel)
    la_range(s, e, &o, &a);

    la_col_edge[c] = c ? ((prev ^ la_sample(s)) & 0xFFFF) : 0;
    la_col_or[c]   = o;
    la_col_and[c]  = a;
    prev = la_sample(e - 1);
    n = c + 1;
  }

  return(n);
}

//v1.01j2: x of a sample on the screen, -1 when not shown
static int32 la_sample_x(uint32 i)
{
  uint32 d;

  if((i == LA_NO_TRIG) || (i < la_first))
    return(-1);

  d = i - la_first;
  d = (la_zoom >= 0) ? (d >> la_zoom) : (d << (-la_zoom));

  return((d < LA_TRACE_W) ? (int32)(LA_TRACE_X + d) : -1);
}

//Sample under a screen x
static uint32 la_x_sample(uint32 x)
{
  uint32 d = (x > LA_TRACE_X) ? (x - LA_TRACE_X) : 0;
  uint32 i = la_first + ((la_zoom >= 0) ? (d << la_zoom) : (d >> (-la_zoom)));

  return((i < la_samples()) ? i : (la_samples() ? (la_samples() - 1) : 0));
}

//A dashed line over the traces with a letter on top
LA_NOINLINE static void la_draw_marker(uint32 i, uint32 color, const char *letter)
{
  int32 x = la_sample_x(i);

  if(x < 0)
    return;

  display_set_fg_color(color);
  display_draw_vert_dashes(x, LA_AREA_Y + 12, LA_AREA_Y + LA_AREA_H - 2, 4, 3);
  display_set_font(&font_2);
  display_text(((x + 10) < 799) ? (x + 2) : (x - 9), LA_AREA_Y, (int8 *)letter);
}

//v1.01j3: text of an event: t short (band), colour; long text for the table into l (may be 0)
static uint32 la_ev_text(const LA_EV *ev, uint32 second, char *t)
{
  static const char hx[] = "0123456789ABCDEF";
  uint32 v = second ? ev->v2 : ev->v;
  uint32 color = WHITE_COLOR;
  char  *p = t;

  *p = 0;

  switch(ev->type)
  {
    case LA_EVT_START:   la_cat(t, "S");  color = GREEN_COLOR; break;
    case LA_EVT_RESTART: la_cat(t, "Sr"); color = GREEN_COLOR; break;
    case LA_EVT_STOP:    la_cat(t, "P");  color = ORANGE_COLOR; break;
    case LA_EVT_CS_ON:   la_cat(t, "CS"); color = GREEN_COLOR; break;
    case LA_EVT_CS_OFF:  la_cat(t, "/CS"); color = ORANGE_COLOR; break;
    case LA_EVT_ERROR:   la_cat(t, "too slow"); color = RED_COLOR; break;

#if 0 //v1.01j5: in the chosen format (HEX, 0xHEX, DEC, BIN)
    case LA_EVT_ADDR:
      *p++ = 'A';
      *p++ = ':';
      *p++ = hx[(v >> 5) & 7];
      *p++ = hx[(v >> 1) & 15];
      la_cat(p, (v & 1) ? " R" : " W");
      color = 0x0080C0FF;
      break;

    default:
      *p++ = hx[(v >> 4) & 15];
      *p++ = hx[v & 15];
      *p = 0;
#endif
    case LA_EVT_ADDR:
    {
      uint32 ox = la_hex0x;
      uint32 f = la_fmt;     //v1.01j6: the address in its own format

      la_fmt = la_fmt_addr;
      la_hex0x = la_hex0x_addr;
      *p++ = 'A';
      *p++ = ':';
      p = la_cat_val(p, v >> 1, 7);
      la_fmt = f;
      la_hex0x = ox;
      la_cat(p, (v & 1) ? " R" : " W");
      color = ORANGE_COLOR;
      (void)hx;
      break;
    }

    //v1.01j6
    case LA_EVT_RESET:    la_cat(t, "Reset");    color = GREEN_COLOR;  break;
    case LA_EVT_PRESENCE: la_cat(t, "Presence"); color = GREEN_COLOR;  break;
    case LA_EVT_BREAK:    la_cat(t, "Break");    color = GREEN_COLOR;  break;
    case LA_EVT_IRREP:    la_cat(t, "Repeat");   color = 0x00C0C0C0;   break;

    case LA_EVT_SYNC:
      la_cat_val(la_cat(t, "Sync "), v, 8);
      break;

    case LA_EVT_PID:
    {
      uint32 ox = la_hex0x;
      uint32 f = la_fmt;     //the ID in the PID format (its own, as the address)

      la_fmt = la_fmt_addr;
      la_hex0x = la_hex0x_addr;
      la_cat_val(la_cat(t, "ID "), ev->v2, 8);
      la_fmt = f;
      la_hex0x = ox;
      color = ORANGE_COLOR;
      break;
    }

    case LA_EVT_CANID:
    {
      uint32 ox = la_hex0x;
      uint32 f = la_fmt, id = v | ((ev->v2 & 0xFFF) << 16);

      la_fmt = la_fmt_addr;
      la_hex0x = la_hex0x_addr;
      p = la_cat_val(la_cat(t, "ID "), id, (ev->flags & LA_EVF_EXT) ? 29 : 11);
      la_fmt = f;
      la_hex0x = ox;
      p = la_catu(la_cat(p, (ev->flags & LA_EVF_RTR) ? " RTR " : " L"), ev->v2 >> 12);
      color = ORANGE_COLOR;
      break;
    }

    case LA_EVT_CRC:
      la_cat_val(la_cat(t, (la_proto == LA_PROTO_LIN) ? "Sum " : "CRC "), v, (la_proto == LA_PROTO_LIN) ? 8 : 15);
      color = (ev->flags & (LA_EVF_CRC | LA_EVF_NACK)) ? color : GREEN_COLOR;
      break;

    case LA_EVT_SLOT:
      p = la_catu(la_cat(t, ev->v2 ? "" : "SC "), ev->v2);
      la_cat_val(la_cat(p, ":"), v, 8);
      color = ev->v2 ? WHITE_COLOR : ORANGE_COLOR;
      break;

    case LA_EVT_LED:
      *p++ = '#';
      *p++ = hx[(v >> 4) & 15];          //R
      *p++ = hx[v & 15];
      *p++ = hx[(v >> 12) & 15];         //G
      *p++ = hx[(v >> 8) & 15];
      *p++ = hx[(ev->v2 >> 4) & 15];     //B
      *p++ = hx[ev->v2 & 15];
      *p = 0;
      color = 0x00B0F060;
      break;

    case LA_EVT_IR:
    {
      uint32 ox = la_hex0x;
      uint32 f = la_fmt;

      la_fmt = la_fmt_addr;
      la_hex0x = la_hex0x_addr;
      p = la_cat_val(la_cat(t, "A"), v, (v > 0xFF) ? 16 : 8);
      la_fmt = f;
      la_hex0x = ox;
      la_cat_val(la_cat(p, " C"), ev->v2, 8);
      color = 0x00F08060;
      break;
    }

    default:
      p = la_cat_val(p, v, 8);

      //UART: the character when printable
      if((ev->type == LA_EVT_UART) && (v >= 32) && (v < 127))
      {
        *p++ = ' ';
        *p++ = v;
        *p = 0;
      }
      break;
  }

  if(ev->flags & LA_EVF_NACK)
    color = YELLOW_COLOR;

  if(ev->flags & (LA_EVF_PARITY | LA_EVF_FRAME | LA_EVF_SHORT | LA_EVF_SLOW))
    color = RED_COLOR;

  return(color);
}

//Channel row of an event (second: the MISO part of SPI), LA_NONE = none
static uint32 la_ev_row(const LA_EV *ev, uint32 second)
{
  uint8 *m = la_map[la_proto];

  switch(la_proto)
  {
    case LA_PROTO_I2C:  return(m[0]);
    case LA_PROTO_UART: return(m[ev->sig ? 1 : 0]);
    case LA_PROTO_SPI:
      if((ev->type == LA_EVT_CS_ON) || (ev->type == LA_EVT_CS_OFF))
        return(m[3]);

      return(m[second ? 2 : 1]);
  }

  //v1.01j6: the one line protocols
  return(m[0]);
}

//v1.01l4: font_2 (13 rows): capitals and digits drawn in rows 3 .. 10 (font_2.c), for the text in the middle of the band
#define LA_BAND_INK_TOP 3
#define LA_BAND_INK_H   8

//v1.01j3: the decoded values over the rows of their signals (a box from the first to the last sample, the text when it fits)
LA_NOINLINE static void la_draw_band(uint32 nch, uint32 rh)
{
  uint32 i, k, row, color, last = la_first + la_shown(), drawn = 0, tw;
  int32  x0, x1;
  char   t[16];

  if(!la_nev)
    return;

  display_set_font(&font_2);

  for(i = la_ev_find(la_first); (i < la_nev) && (la_ev[i].s <= last) && (drawn < 1500); i++)
  {
    const LA_EV *ev = &la_ev[i];

    for(k = 0; k < ((ev->type == LA_EVT_SPI) ? 2 : 1); k++)
    {
      row = la_ev_row(ev, k);

#if 0 //v1.01k5: the row of the channel (hidden channels)
      if((row == LA_NONE) || (row >= nch))
        continue;
#endif
      if(row >= 16)
        continue;

      row = la_ch_row[row];

      if((row == LA_NONE) || (row >= nch))
        continue;

      x0 = la_sample_x((ev->s < la_first) ? la_first : ev->s);
      x1 = la_sample_x(ev->e);

      if(x0 < 0)
        x0 = LA_TRACE_X;

      if(x1 < 0)
        x1 = LA_TRACE_X + LA_TRACE_W - 1;

      color = la_ev_text(ev, k, t);
      tw    = la_text_w(t);

      {
        uint32 ym = LA_AREA_Y + (row * rh) + (rh / 2);

        display_set_fg_color(color);

        if((uint32)(x1 - x0) >= (tw + 4))
        {
          //Box with the text
#if 0 //v1.01l3: 3 px higher downwards, the text no more on the bottom line (Dusan)
          display_set_fg_color(0x00101010);
          display_fill_rect(x0, ym - 7, x1 - x0, 13);
          display_set_fg_color(la_proto_color(la_proto));     //v1.01j4: the frame in the colour of the protocol (as the scope)
          display_draw_rect(x0, ym - 7, x1 - x0, 13);
          display_set_fg_color(color);
          display_text(x0 + ((x1 - x0 - tw) / 2), ym - 6, (int8 *)t);
#endif
#if 0 //v1.01l4: the letters in the middle (the gap above was larger), rounded corners (Dusan)
          display_set_fg_color(0x00101010);
          display_fill_rect(x0, ym - 7, x1 - x0, 16);     //v1.01l3: rows ym - 7 .. ym + 9
          display_set_fg_color(la_proto_color(la_proto));
          display_draw_rect(x0, ym - 7, x1 - x0, 16);
          display_set_fg_color(color);
          display_text(x0 + ((x1 - x0 - tw) / 2), ym - 5, (int8 *)t);     //v1.01l3: font_2 13 px in the middle
#endif
          //v1.01l4: frame rows ym - 8 .. ym + 7, inside 14 rows; the capitals and digits of font_2 are its rows 3 .. 10
          //(LA_BAND_INK_TOP, LA_BAND_INK_H): 3 rows above and below them
          {
            uint32 by = ym - 8, bh = 15, ty;

            ty = by + 1 + (((bh - 1) - LA_BAND_INK_H) / 2) - LA_BAND_INK_TOP;
            display_set_fg_color(0x00101010);
            display_fill_rounded_rect(x0, by, x1 - x0, bh, 3);
            display_set_fg_color(la_proto_color(la_proto));
            display_draw_rounded_rect(x0, by, x1 - x0, bh, 3);
            display_set_fg_color(color);
            display_text(x0 + ((x1 - x0 - tw) / 2), ty, (int8 *)t);
          }
        }
        else
        {
          //Too narrow: a mark
          display_draw_vert_line(x0, ym - 6, ym + 6);
        }
      }

      drawn++;
    }
  }
}

LA_NOINLINE static void la_draw_traces(void)
{
#if 0 //v1.01j2: 8 shown when 8 channels are chosen
  uint32 nch = la_channels();
#endif
#if 0 //v1.01k5: rows without the hidden channels
  uint32 nch = la_disp_channels();
  uint32 rh  = LA_AREA_H / nch;
#endif
  uint32 nch = la_rows_make();
  uint32 rh  = LA_AREA_H / nch;
  uint32 ncol, ch, c, bit, yh, yl, x, row;
  char   t[24];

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

  for(row = 0; row < nch; row++)
  {
    ch  = la_row_ch[row];     //v1.01k5
    bit = 1 << ch;
    yh  = LA_AREA_Y + (row * rh) + 3;
    yl  = LA_AREA_Y + ((row + 1) * rh) - 4;

    //Row separator and label
    display_set_fg_color(0x00202020);
    display_draw_horz_line(LA_AREA_Y + ((row + 1) * rh) - 1, 0, 799);

#if 0 //v1.01k5: colour of the channel (Inputs), black on a light box
    display_set_fg_color(la_ch_color[ch & 7]);
    la_ch_name(ch, t);
    display_set_font(&font_2);
    display_text(4, ((yh + yl) / 2) - 6, (int8 *)t);
#endif
    la_ch_name(ch, t);
    display_set_font(&font_2);
    la_ch_label(4, ((yh + yl) / 2) - 6, ch, t);
    display_set_fg_color(la_chc(ch));

    //v1.01j3: a channel the record does not have (8 channel record, 16 chosen)
    if(ch >= la_channels())
    {
      display_set_fg_color(0x00606060);
      display_text(LA_TRACE_X + 10, ((yh + yl) / 2) - 6, (int8 *)"no data in this record: Capture again");
      continue;
    }

    for(c = 0; c < ncol; c++)
    {
      x = LA_TRACE_X + c;

      if(((la_col_or[c] & bit) && !(la_col_and[c] & bit)) || (la_col_edge[c] & bit))
        display_draw_vert_line(x, yh, yl);        //changes in or into the column
      else
        display_draw_pixel(x, (la_col_and[c] & bit) ? yh : yl);
    }
  }

  //v1.01j2: measurement channel marked, trigger and cursors
  display_set_fg_color(WHITE_COLOR);

#if 0 //v1.01k5: the row of the channel
  if(la_meas_ch < nch)     //v1.01j5: fewer channels shown
    display_draw_vert_line(LA_LABEL_W - 2, LA_AREA_Y + (la_meas_ch * rh) + 3, LA_AREA_Y + ((la_meas_ch + 1) * rh) - 4);
#endif
  if((la_meas_ch < 16) && (la_ch_row[la_meas_ch] < nch))
    display_draw_vert_line(LA_LABEL_W - 2, LA_AREA_Y + (la_ch_row[la_meas_ch] * rh) + 3, LA_AREA_Y + ((la_ch_row[la_meas_ch] + 1) * rh) - 4);
  la_draw_band(nch, rh);     //v1.01j3
  la_draw_marker(la_trig_pos, LA_TRIG_COLOR, "T");
  la_draw_marker(la_cur_a, LA_CUR_A_COLOR, "A");
  la_draw_marker(la_cur_b, LA_CUR_B_COLOR, "B");
}

//Scroll box: the overview (changes in each part of the record, more = higher), the shown part in a white frame
LA_NOINLINE static void la_draw_bar(void)
{
  uint32 total = la_samples();
  uint32 c, wx, ww, h, on = (la_view == LA_VIEW_TRACES);

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_BAR_Y - 2, 799, 480 - LA_BAR_Y + 1);

  //Frame as in the scope
  display_set_fg_color(0x00606060);
  display_draw_rect(LA_BAR_X, LA_BAR_Y, LA_BAR_W, LA_BAR_H);

  if(total && on)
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

    //v1.01j2: trigger in the record
    if(la_trig_pos != LA_NO_TRIG)
    {
      display_set_fg_color(LA_TRIG_COLOR);
      c = ((uint32)(((uint64)la_trig_pos * LA_BAR_IN) / total)) + 4;
      display_draw_vert_line(c, LA_BAR_Y + 1, LA_BAR_Y + 19);
    }
  }

  //Zoom out / in (font_5)
  la_button_f(LA_ZOUT_X, LA_ZOOM_Y, LA_ZOOM_W, LA_ZOOM_H, "-", 0x00303030, on ? WHITE_COLOR : 0x00606060, &font_5);
  la_button_f(LA_ZIN_X,  LA_ZOOM_Y, LA_ZOOM_W, LA_ZOOM_H, "+", 0x00303030, on ? WHITE_COLOR : 0x00606060, &font_5);

  //v1.01l2: T jumps to the trigger (orange when the record has one)
  la_button_f(LA_TJ_X, LA_ZOOM_Y, LA_ZOOM_W, LA_ZOOM_H, "T", 0x00303030,     //v1.01l3: as wide as - / +
              (on && total && (la_trig_pos != LA_NO_TRIG)) ? LA_TRIG_COLOR : 0x00606060, &font_3);
}

//Position and zoom in the result line when the traces are shown
//v1.01j2: a frequency as text: "81.3 kHz"
static char *la_cat_hz(char *d, float hz)
{
  if(hz >= 1000000.0f)
    return(la_cat(la_cat1(d, (uint32)((hz / 100000.0f) + 0.5f)), " MHz"));

  if(hz >= 1000.0f)
    return(la_cat(la_cat1(d, (uint32)((hz / 100.0f) + 0.5f)), " kHz"));

  return(la_cat(la_cat1(d, (uint32)((hz * 10.0f) + 0.5f)), " Hz"));
}

//v1.01j2: cursors and the pulse at cursor A (or B) on the measurement channel: high, low, period, frequency, duty
LA_NOINLINE static void la_meas_text(char *t)
{
  uint32 total = la_samples(), rate = la_got_rate ? la_got_rate : 1;
  uint32 c, bit = 1 << la_meas_ch, lvl, j, k, m, d;
  char  *p = t;

  *p = 0;

  if((la_cur_a != LA_NO_TRIG) && (la_cur_b != LA_NO_TRIG))
  {
    d = (la_cur_b > la_cur_a) ? (la_cur_b - la_cur_a) : (la_cur_a - la_cur_b);
    p = la_cat(p, "A-B ");
    p = la_cat_time(p, (float)d / (float)rate);

    if(d)
    {
      p = la_cat(p, " = ");
      p = la_cat_hz(p, (float)rate / (float)d);
    }

    p = la_cat(p, " | ");
  }

  c = (la_cur_a != LA_NO_TRIG) ? la_cur_a : la_cur_b;

  if((c == LA_NO_TRIG) || (c >= total))
    return;

  //The run of the level at c, the next run after it
  lvl = la_sample(c) & bit;

  for(j = c; (j > 0) && ((la_sample(j - 1) & bit) == lvl); j--)
    ;

  for(k = c; (k < total) && ((la_sample(k) & bit) == lvl); k++)
    ;

  for(m = k; (m < total) && ((la_sample(m) & bit) != lvl); m++)
    ;

  p = la_cat(p, "D");
  p = la_catu(p, la_meas_ch);
  p = la_cat(p, (c == la_cur_a) ? "@A " : "@B ");

  if((j == 0) || (m >= total))
  {
    p = la_cat(p, lvl ? "high " : "low ");
    p = la_cat_time(p, (float)(k - j) / (float)rate);
    la_cat(p, (j == 0) ? " (from the start)" : " (to the end)");
    return;
  }

  {
    uint32 hi = lvl ? (k - j) : (m - k);
    uint32 lo = lvl ? (m - k) : (k - j);
    uint32 per = m - j;

    p = la_cat(p, "H ");
    p = la_cat_time(p, (float)hi / (float)rate);
    p = la_cat(p, " L ");
    p = la_cat_time(p, (float)lo / (float)rate);
    p = la_cat(p, " T ");
    p = la_cat_time(p, (float)per / (float)rate);
    p = la_cat(p, " ");
    p = la_cat_hz(p, (float)rate / (float)per);
    p = la_cat(p, " ");
    p = la_catu(p, (hi * 100) / per);
    la_cat(p, "%");
  }
}

LA_NOINLINE static void la_view_text(void)
{
  char   t[100], *p;
  uint32 rate = la_got_rate ? la_got_rate : 1;
  float  px;

  if((la_view != LA_VIEW_TRACES) || !la_got_bytes)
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

  //v1.01j2: with cursors the measurement instead
  if((la_cur_a != LA_NO_TRIG) || (la_cur_b != LA_NO_TRIG))
    la_meas_text(t);

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_LINE3_Y, 799, 16);
  display_set_font(&font_0);
  display_set_fg_color(0x00A0A0A0);
  display_text(4, LA_LINE3_Y, (int8 *)t);
}

//Inputs view: 8 rows, 16 channels in two columns
//v1.01k5: text colour on a colour button (dark text on the light colours)
static uint32 la_on_color(uint32 c)
{
  return(((c == 2) || (c == 4) || (c == 5) || (c == 7) || (c == 8) || (c == 9)) ? BLACK_COLOR : WHITE_COLOR);
}

//v1.01k5: the colour button of a channel: filled with its colour, its name in it, "hidden" when hidden
LA_NOINLINE static void la_color_button(uint32 x, uint32 y, uint32 w, uint32 h, uint32 ch)
{
  uint32 set = la_set_now();
  uint32 c   = la_ch_col[set][ch] % LA_COLORS;
  const char *t = la_ch_hide[set][ch] ? "hidden" : la_ch_uname[set][ch];

  la_button_f(x, y, w, h, t, (c == LA_COL_BLACK) ? BLACK_COLOR : la_palette[c], la_on_color(c), &font_2);

  if(c == LA_COL_BLACK)
  {
    display_set_fg_color(0x00C8C8C8);     //black: a light frame
    display_draw_rounded_rect(x, y, w, h, 3);
  }
}

//v1.01l2: a channel button in the colour of the channel (Inputs), Trigger window and its channel list (Dusan):
//not chosen = dark with a 2 px frame and the text in the colour, chosen = filled with the colour and a white 2 px frame.
//Black: dark grey fill / frame, the name on a light box as at the traces. t2 (pin) a second line in font_0, may be "".
LA_NOINLINE static void la_chan_btn(uint32 x, uint32 y, uint32 w, uint32 h, const char *t1, const char *t2, uint32 ch, uint32 chosen)
{
  uint32 c   = la_ch_col[la_set_now()][ch & 15] % LA_COLORS;
  uint32 col = la_palette[c];
  uint32 th, ty, tw;

  display_set_fg_color(chosen ? col : 0x00181818);
  display_fill_rounded_rect(x, y, w, h, 3);
  display_set_fg_color(chosen ? WHITE_COLOR : col);
  display_draw_rounded_rect(x, y, w, h, 3);
  display_draw_rounded_rect(x + 1, y + 1, w - 2, h - 2, 3);

  display_set_font(&font_3);
  th = t2[0] ? 33 : font_3.height;
  ty = y + ((h > th) ? ((h - th) / 2) : 0);
  tw = la_text_w(t1);

  if(chosen)
  {
    display_set_fg_color((c == LA_COL_BLACK) ? WHITE_COLOR : la_on_color(c));
    display_text(x + ((w > tw) ? ((w - tw) / 2) : 0), ty, (int8 *)t1);
  }
  else
    la_ch_label(x + ((w > tw) ? ((w - tw) / 2) : 0), ty, ch, t1);

  if(t2[0])
  {
    display_set_font(&font_0);
    display_set_fg_color(chosen ? ((c == LA_COL_BLACK) ? WHITE_COLOR : la_on_color(c)) : 0x00B0B0B0);
    tw = la_len(t2) * 8;
    display_text(x + ((w > tw) ? ((w - tw) / 2) : 0), ty + 17, (int8 *)t2);
  }
}

#if 0 //v1.01k6: own window, narrower level, Trace box (new below)
LA_NOINLINE static void la_draw_inputs(void)
{
  uint32 nch = la_inp_wide ? 16 : 8;
  uint32 ch, x, y, hz;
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

  for(ch = 0; ch < nch; ch++)
  {
    x = 8 + ((ch / 8) * 396);
    y = LA_AREA_Y + 4 + ((ch % 8) * 42);

#if 0 //v1.01j5: "D3  CH3  PB3"
    la_ch_name(ch, t);
    display_set_font(&font_3);
    display_set_fg_color(la_ch_color[ch & 7]);
    display_text(x, y + 10, (int8 *)t);
#endif
#if 0 //v1.01k5: the colour of the channel, a colour button (colour, name, hide), the level narrower
    la_ch_fullname(ch, t);
    display_set_font(&font_2);
    display_set_fg_color(la_ch_color[ch & 7]);
    display_text(x, y + 12, (int8 *)t);

    if(la_inp_edges[ch])
    {
      //Pulses: edges / 2 in the time of the short capture (1 MS/s)
      hz = (uint32)(((uint64)la_inp_edges[ch] * 1000000) / (2 * la_inp_n));

      p = la_cat(t, "pulses ~");
      p = la_catu(p, hz);
      p = la_cat(p, " Hz");
      la_button(x + 90, y + 4, 280, 32, t, 0x00605000, YELLOW_COLOR);
    }
    else if(la_inp_level & (1 << ch))
      la_button(x + 90, y + 4, 280, 32, "1  (high)", 0x00006000, WHITE_COLOR);
    else
      la_button(x + 90, y + 4, 280, 32, "0  (low)", 0x00303030, 0x00A0A0A0);
#endif
    la_ch_fullname(ch, t);
    display_set_font(&font_2);
    la_ch_label(x, y + 12, ch, t);
    la_color_button(x + 92, y + 4, 76, 32, ch);

    if(la_inp_edges[ch])
    {
      //Pulses: edges / 2 in the time of the short capture (1 MS/s)
      hz = (uint32)(((uint64)la_inp_edges[ch] * 1000000) / (2 * la_inp_n));

      p = la_cat(t, "pulses ~");
      p = la_catu(p, hz);
      p = la_cat(p, " Hz");
      la_button(x + 174, y + 4, 196, 32, t, 0x00605000, YELLOW_COLOR);
    }
    else if(la_inp_level & (1 << ch))
      la_button(x + 174, y + 4, 196, 32, "1  (high)", 0x00006000, WHITE_COLOR);
    else
      la_button(x + 174, y + 4, 196, 32, "0  (low)", 0x00303030, 0x00A0A0A0);
  }

  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
#if 0 //v1.01j2: units as in the scope
  display_text(8, LA_AREA_Y + LA_AREA_H - 16, (int8 *)"1 MS/s, 16 ms every 0.2 s. Test: an input to GND must show 0.");
#endif
#if 0 //v1.01k5: + the colour button
  display_text(8, LA_AREA_Y + LA_AREA_H - 16, (int8 *)"1MSa/s, 16 ms every 0.2 s. Test: an input to GND must show 0.");
#endif
  display_text(8, LA_AREA_Y + LA_AREA_H - 16, (int8 *)"1MSa/s, 16 ms every 0.2 s. Test: an input to GND must show 0. Tap a channel: colour, name, hide.");
}
#endif
//v1.01k6: Inputs in its own window with a rounded frame down to the bottom (no scroll box), the level narrower, a Trace box
//per channel (shown in the traces), Dusan 18. 12.
#define LA_INP_Y        (LA_AREA_Y + 10)        //first row
#define LA_INP_ROW      42
#define LA_INP_H        (479 - LA_AREA_Y)       //the window down to the bottom
#if 0 //v1.01l2: an ALL button at the left, the level narrower (Dusan)
#define LA_INP_COLX(c)  (14 + ((c) * 390))
#define LA_INP_BOX      300                     //x of the Trace box in a column
#endif
#if 0 //v1.01l3: All / None of each column between the level and the Trace box (Dusan)
#define LA_INP_COLX(c)  (58 + ((c) * 380))      //v1.01l2
#define LA_INP_BOX      262                     //v1.01l2: x of the Trace box in a column
#define LA_INP_ALLX     12                      //v1.01l2: ALL = Trace of all channels on / off
#define LA_INP_ALLW     36
#endif
#define LA_INP_LVW      80                      //v1.01l2: width of the level ("1  high", "~500000 Hz")
#define LA_INP_COLX(c)  (14 + ((c) * 390))      //v1.01l3
#if 0 //v1.01l4: the colour boxes as wide as their texts, All / None wider; the x positions per column (la_inp_col_set)
#define LA_INP_AN_X     260                     //v1.01l3: x of the All / None button in a column (Trace of its 8 channels)
#define LA_INP_AN_W     34
#define LA_INP_BOX      302                     //v1.01l3: x of the Trace box in a column
#endif
#define LA_INP_AN_H     ((7 * LA_INP_ROW) + 32) //v1.01l3: over the 8 rows (All the upper half, None the lower one)
#define LA_INP_AN_W     44                      //v1.01l4: All / None wider (Dusan)
#define LA_INP_CBX      92                      //v1.01l4: x of the colour box in a column
#define LA_INP_LVX      la_inp_lvx              //v1.01l4: x of the level, the All / None button and the Trace box in the
#define LA_INP_AN_X     la_inp_anx              //column set by la_inp_col_set
#define LA_INP_BOX      la_inp_bx

static uint32 la_inp_cw[2] = { 50, 50 };       //v1.01l4: width of the colour boxes of a column (la_draw_inputs)
static uint32 la_inp_lvx = 148, la_inp_anx = 234, la_inp_bx = 286;

//v1.01l4: the colour boxes of a column as wide as the widest text in it ("hidden" or the name) + 12 px, 50 .. 76 px
static void la_inp_widths(uint32 nch, uint32 set)
{
  uint32 ch, w;

  la_inp_cw[0] = la_inp_cw[1] = 50;
  display_set_font(&font_2);

  for(ch = 0; ch < nch; ch++)
  {
    w = la_text_w(la_ch_hide[set][ch] ? "hidden" : la_ch_uname[set][ch]) + 12;

    if(w > 76)
      w = 76;

    if(w > la_inp_cw[ch / 8])
      la_inp_cw[ch / 8] = w;
  }
}

static void la_inp_col_set(uint32 col)
{
  la_inp_lvx = LA_INP_CBX + la_inp_cw[col & 1] + 6;
  la_inp_anx = la_inp_lvx + LA_INP_LVW + 6;
  la_inp_bx  = la_inp_anx + LA_INP_AN_W + 8;
}

LA_NOINLINE static void la_draw_inputs(void)
{
  uint32 nch = la_inp_wide ? 16 : 8;
  uint32 ch, x, y, hz, set = la_set_now();
  char   t[40], *p;

  la_inp_widths(nch, set);     //v1.01l4

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_AREA_Y, 799, LA_INP_H);
  display_set_fg_color(0x00606060);
  display_draw_rounded_rect(4, LA_AREA_Y + 1, 791, LA_INP_H - 3, 6);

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

  for(ch = 0; ch < nch; ch++)
  {
    x = LA_INP_COLX(ch / 8);
    y = LA_INP_Y + ((ch % 8) * LA_INP_ROW);
    la_inp_col_set(ch / 8);     //v1.01l4

    //Name (the letters in the middle of the buttons), colour button, level, Trace box
    la_ch_fullname(ch, t);
    display_set_font(&font_2);
    la_ch_label(x, y + 14, ch, t);
#if 0 //v1.01l4: as wide as the texts of the column
    la_color_button(x + 92, y + 4, 76, 32, ch);
#endif
    la_color_button(x + LA_INP_CBX, y + 4, la_inp_cw[ch / 8], 32, ch);     //v1.01l4

    if(la_inp_edges[ch])
    {
      //Pulses: edges / 2 in the time of the short capture (1 MS/s)
      hz = (uint32)(((uint64)la_inp_edges[ch] * 1000000) / (2 * la_inp_n));

      p = la_cat(t, "~");
      p = la_catu(p, hz);
      p = la_cat(p, " Hz");
#if 0 //v1.01l2: narrower
      la_button_f(x + 174, y + 4, 118, 32, t, 0x00605000, YELLOW_COLOR, &font_2);
#endif
      la_button_f(x + LA_INP_LVX, y + 4, LA_INP_LVW, 32, t, 0x00605000, YELLOW_COLOR, &font_2);     //v1.01l4 (l2: x + 174)
    }
#if 0 //v1.01l2: narrower
    else if(la_inp_level & (1 << ch))
      la_button_f(x + 174, y + 4, 118, 32, "1  high", 0x00006000, WHITE_COLOR, &font_2);
    else
      la_button_f(x + 174, y + 4, 118, 32, "0  low", 0x00303030, 0x00A0A0A0, &font_2);
#endif
    else if(la_inp_level & (1 << ch))
      la_button_f(x + LA_INP_LVX, y + 4, LA_INP_LVW, 32, "1  high", 0x00006000, WHITE_COLOR, &font_2);     //v1.01l4 (l2: x + 174)
    else
      la_button_f(x + LA_INP_LVX, y + 4, LA_INP_LVW, 32, "0  low", 0x00303030, 0x00A0A0A0, &font_2);     //v1.01l4 (l2: x + 174)

    display_set_fg_color(0x00A0A0A0);
    display_draw_rect(x + LA_INP_BOX, y + 10, 20, 20);

    if(!la_ch_hide[set][ch])
    {
      display_set_fg_color(0x0000A000);
      display_fill_rect(x + LA_INP_BOX + 2, y + 12, 16, 16);
      display_set_fg_color(WHITE_COLOR);
      display_draw_line(x + LA_INP_BOX + 5, y + 20, x + LA_INP_BOX + 9, y + 25);
      display_draw_line(x + LA_INP_BOX + 9, y + 25, x + LA_INP_BOX + 16, y + 14);
      display_draw_line(x + LA_INP_BOX + 5, y + 21, x + LA_INP_BOX + 9, y + 26);
      display_draw_line(x + LA_INP_BOX + 9, y + 26, x + LA_INP_BOX + 16, y + 15);
    }

    display_set_font(&font_2);
    display_set_fg_color(la_ch_hide[set][ch] ? 0x00808080 : WHITE_COLOR);
    display_text(x + LA_INP_BOX + 26, y + 14, (int8 *)"Trace");
  }

#if 0 //v1.01l3: All / None per column (below)
  //v1.01l2: ALL, a tall button left of the rows: green when all channels are shown, the letters one under the other
  {
    uint32 all = 1, h = (7 * LA_INP_ROW) + 32, k;
    static const char *const l[3] = { "A", "L", "L" };

    for(ch = 0; ch < nch; ch++)
      if(la_ch_hide[set][ch])
        all = 0;

    la_button(LA_INP_ALLX, LA_INP_Y + 4, LA_INP_ALLW, h, "", all ? 0x00006000 : 0x00303030, WHITE_COLOR);
    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);

    for(k = 0; k < 3; k++)
      display_text(LA_INP_ALLX + ((LA_INP_ALLW - la_text_w(l[k])) / 2), LA_INP_Y + 4 + (h / 2) - 30 + (k * 20), (int8 *)l[k]);
  }
#endif
  //v1.01l3: a split button per column of 8 channels: All (upper half, green when all 8 are shown), None (lower half,
  //red when all 8 are hidden), a 4 px gap between the halves
  {
    uint32 c, k, shown, hh = (LA_INP_AN_H - 4) / 2;

    for(c = 0; c < (nch / 8); c++)
    {
      la_inp_col_set(c);     //v1.01l4
      x = LA_INP_COLX(c) + LA_INP_AN_X;
      shown = 0;

      for(k = 0; k < 8; k++)
        if(!la_ch_hide[set][(c * 8) + k])
          shown++;

      la_button_f(x, LA_INP_Y + 4, LA_INP_AN_W, hh, "All", (shown == 8) ? 0x00006000 : 0x00303030, WHITE_COLOR, &font_2);
      la_button_f(x, LA_INP_Y + 4 + hh + 4, LA_INP_AN_W, hh, "None", (shown == 0) ? 0x00702020 : 0x00303030, WHITE_COLOR, &font_2);
    }
  }

  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
#if 0 //v1.01l2: + ALL
  display_text(14, LA_INP_Y + (8 * LA_INP_ROW) + 14, (int8 *)"1MSa/s, 16 ms every 0.2 s. Test: an input to GND must show 0.");
  display_text(14, LA_INP_Y + (8 * LA_INP_ROW) + 32, (int8 *)"Tap a name or a colour: colour and name. Trace: the channel shown in the traces.");
#endif
  display_text(14, LA_INP_Y + (8 * LA_INP_ROW) + 14, (int8 *)"1MSa/s, 16 ms every 0.2 s. Test: an input to GND must show 0.");
#if 0 //v1.01l3: All / None
  display_text(14, LA_INP_Y + (8 * LA_INP_ROW) + 32, (int8 *)"Tap a name or a colour: colour and name. Trace: shown in the traces. ALL: all on / off.");
#endif
  display_text(14, LA_INP_Y + (8 * LA_INP_ROW) + 32, (int8 *)"Tap a name or a colour: colour and name. Trace: shown in the traces. All / None: 8 channels.");
}

//v1.01j3: table of the decoded data: number, time (from the trigger, else from the start), what, value
#define LA_TAB_ROWS     ((LA_AREA_H - 20) / 16)
static uint32 la_tab_first = 0;

LA_NOINLINE static void la_draw_table(void)
{
  uint32 i, k, color, rate = la_got_rate ? la_got_rate : 1;
  uint32 ref = (la_trig_pos != LA_NO_TRIG) ? la_trig_pos : 0;
  char   t[100], v[16], *p;
  static const char *const names[] = { "", "START", "RESTART", "STOP", "ADDRESS", "DATA", "UART", "SPI", "CS on", "CS off", "ERROR" };

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_AREA_Y, 799, LA_AREA_H);
  display_set_font(&font_0);

  if(!la_nev)
  {
    display_set_fg_color(0x00A0A0A0);
    display_text(8, LA_AREA_Y + 4, (int8 *)(LA_PROTO_DECODED(la_proto) ? "No decoded data: set the signals in Decoder, then Capture" :
                                                                          "This protocol is not decoded yet (I2C, UART, SPI are)"));
    return;
  }

  if(la_tab_first >= la_nev)
    la_tab_first = la_nev - 1;

  display_set_fg_color(0x00808080);
  display_text(8, LA_AREA_Y + 2, (int8 *)"     #  time                what      value");

  for(k = 0; k < LA_TAB_ROWS; k++)
  {
    const LA_EV *ev;
    float  dt;

    i = la_tab_first + k;

    if(i >= la_nev)
      break;

    ev = &la_ev[i];

    p = t;
    {
      char nb[12];
      uint32 l;

      la_catu(nb, i + 1);

      for(l = la_len(nb); l < 6; l++)
        *p++ = ' ';

      p = la_cat(p, nb);
      p = la_cat(p, "  ");
    }

    dt = ((ev->s >= ref) ? (float)(ev->s - ref) : (float)(ref - ev->s)) / (float)rate;

    if(ev->s < ref)
      *p++ = '-';

    p = la_cat_time(p, dt);

    while((p - t) < 28)
      *p++ = ' ';

    *p = 0;

    p = la_cat(p, (ev->type < (sizeof(names) / sizeof(names[0]))) ? names[ev->type] : "?");

    if(ev->type == LA_EVT_UART)
      p = la_cat(p, ev->sig ? " TX" : " RX");

    while((p - t) < 38)
      *p++ = ' ';

    *p = 0;

    color = la_ev_text(ev, 0, v);
    p = la_cat(p, v);

    if(ev->type == LA_EVT_SPI)
    {
      la_ev_text(ev, 1, v);
      p = la_cat(p, " / ");
      p = la_cat(p, v);
    }

    //v1.01j4: I2C: the chip of the address, the register after a write address (\chips\i2c)
    if(ev->type == LA_EVT_ADDR)
    {
      const char *cn = la_chip_name(ev->v >> 1);

      if(cn)
        p = la_cat(la_cat(p, "  "), cn);
    }
    else if((ev->type == LA_EVT_DATA) && i && (la_ev[i - 1].type == LA_EVT_ADDR) && !(la_ev[i - 1].v & 1))
    {
      const char *rn = la_chip_reg(la_ev[i - 1].v >> 1, ev->v);

      if(rn)
        p = la_cat(la_cat(p, "  reg "), rn);
    }

    if(ev->flags & LA_EVF_NACK)   p = la_cat(p, "  NACK");
    if(ev->flags & LA_EVF_PARITY) p = la_cat(p, "  parity error");
    if(ev->flags & LA_EVF_FRAME)  p = la_cat(p, "  frame error");
    if(ev->flags & LA_EVF_SHORT)  p = la_cat(p, "  cut by CS");

    display_set_fg_color(color);
    display_text(8, LA_AREA_Y + 20 + (k * 16), (int8 *)t);
  }

  //Position in the list
  display_set_fg_color(0x00202020);
  display_fill_rect(790, LA_AREA_Y + 20, 5, LA_TAB_ROWS * 16);
  display_set_fg_color(GREY_COLOR);
  {
    uint32 h  = LA_TAB_ROWS * 16;
    uint32 bh = (la_nev > LA_TAB_ROWS) ? (((h * LA_TAB_ROWS) / la_nev) + 2) : h;
    uint32 by = (h * la_tab_first) / la_nev;

    if((by + bh) > h)
      by = h - bh;

    display_fill_rect(790, LA_AREA_Y + 20 + by, 5, bh);
  }
}

LA_NOINLINE static void la_draw_area(void)
{
  if(la_view == LA_VIEW_TABLE)     //v1.01j3
  {
    la_draw_table();
    return;
  }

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

#if 0 //v1.01k7: the log too
  if(la_view != LA_VIEW_INPUTS)     //v1.01k6: Inputs down to the bottom, no scroll box
    la_draw_bar();
#endif
  if((la_view != LA_VIEW_INPUTS) && (la_view != LA_VIEW_LOG))     //v1.01k6/k7: Inputs and the log down to the bottom
    la_draw_bar();

  la_show(0, 0, 800, 480);
}

//While moving: only the traces and the scroll box (the position text after the touch)
LA_NOINLINE static void la_redraw_scroll(void)
{
  display_set_screen_buffer(displaybuffertmp);
  la_draw_traces();
  la_draw_bar();
  la_show(0, LA_AREA_Y, 800, 480 - LA_AREA_Y);
}

LA_NOINLINE static void la_redraw_text(void)
{
  display_set_screen_buffer(displaybuffertmp);
  la_view_text();
  la_show(0, LA_LINE3_Y, 800, 17);
}

//A message in the result line at once (before a long wait); also called from logic_analyzer.c
LA_NOINLINE void la_busy(const char *text)
{
  la_set_result(text, YELLOW_COLOR);
  display_set_screen_buffer(displaybuffertmp);
#if 0 //v1.01l3: the analyzer stays at the right
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_RES_Y, 799, 16);     //v1.01k5: line 1 (was line 3)
  display_set_font(&font_0);
  display_set_fg_color(YELLOW_COLOR);
  display_text(4, LA_RES_Y, (int8 *)text);
#endif
  la_res_line(text, YELLOW_COLOR);     //v1.01l3
  la_show(0, LA_RES_Y, 800, 17);
}

//----------------------------------------------------------------------------------------------------------------------------------
typedef void (*LA_ITEM_TEXT)(uint32 i, char *t1, char *t2);

#if 0 //v1.01j2: la_pick2 (closes on a tap outside the items and on the buttons at the top, per item enable, 8/16 ch)
//List to pick from (sample rate, record length, channel): a grid of buttons over the page. Items from first_off on are
//grey and cannot be taken. Returns the index, -1 = Cancel.

LA_NOINLINE static int32 la_pick(const char *title, uint32 n, uint32 cols, uint32 current, uint32 first_off, LA_ITEM_TEXT text)
{
  uint32 rows = (n + cols - 1) / cols;
  uint32 cw   = 760 / cols;
  uint32 ch   = 340 / rows;
  uint32 i, x, y, fill, tc;
  char   t1[32], t2[32];

  if(ch > 56)
    ch = 56;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(0x00101010);
  display_fill_rect(0, LA_INFO_Y, 799, 479 - LA_INFO_Y);
  display_set_fg_color(0x00606060);
  display_draw_rect(4, LA_INFO_Y + 2, 791, 479 - LA_INFO_Y - 4);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(20, LA_INFO_Y + 10, (int8 *)title);

  for(i = 0; i < n; i++)
  {
    x = 20 + ((i % cols) * cw);
    y = LA_INFO_Y + 36 + ((i / cols) * ch);

    t1[0] = 0;
    t2[0] = 0;
    text(i, t1, t2);

    fill = (i == current) ? 0x00006000 : 0x00303030;
    tc   = (i >= first_off) ? 0x00606060 : WHITE_COLOR;

    la_button(x, y, cw - 8, ch - 8, t1, fill, tc);

    if(t2[0])
    {
      display_set_font(&font_0);
      display_set_fg_color((i >= first_off) ? 0x00606060 : 0x00A0A0A0);
      display_text(x + 6, y + ch - 26, (int8 *)t2);
    }
  }

  la_button(680, 430, 100, 38, "Cancel", 0x00505050, WHITE_COLOR);
  la_show(0, LA_INFO_Y, 800, 480 - LA_INFO_Y);

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    tp_i2c_wait_for_touch_release();

    if((x >= 680) && (y >= 426))
      return(-1);

    if((x < 20) || (y < (LA_INFO_Y + 36)))
      continue;

    i = (((y - (LA_INFO_Y + 36)) / ch) * cols) + ((x - 20) / cw);

    if(((x - 20) / cw) >= cols)
      continue;

    if((i < n) && (i < first_off))
      return((int32)i);
  }
}

static void la_rate_text(uint32 i, char *t1, char *t2)
{
  la_cat_rate(t1, la_rates[i]);
  (void)t2;
}

static void la_size_text(uint32 i, char *t1, char *t2)
{
  char *p = la_cat_count(t1, la_sizes[i]);

  la_cat(p, " samples");
  la_cat_time(t2, (float)la_sizes[i] / (float)la_rates[la_rate_i]);
}

static uint32 la_pick_nch = 16;

static void la_chan_text(uint32 i, char *t1, char *t2)
{
  if(i == 0)
  {
    la_cat(t1, "none");
    return;
  }

  t1[0] = 'D';
  la_catu(t1 + 1, i - 1);

  //The pin name on the analyzer
  if(la_dev && (la_dev->vid == 0x0925))
    la_catu(la_cat(t2, "CH"), i);
  else if(la_dev && (la_dev->vid != 0x08A9))
    la_catu(la_cat(t2, (i <= 8) ? "PB" : "PD"), (i - 1) & 7);
}

#endif
//v1.01j2: list to pick from (sample rate with 8 / 16 ch, record length, channel): a grid of buttons over the page.
//ok(i) = 0: grey, cannot be taken. Returns the index; -1 = Cancel or a tap outside the items; LA_PICK_BTN + b = a button
//at the top was tapped (the list closes and the page runs that button).
#define LA_PICK_BTN     1000

typedef uint32 (*LA_ITEM_OK)(uint32 i);

static uint32 la_pick_cur2 = 0xFFFF;    //v1.01j3: a second item shown as chosen (the channels in the rate list)
static uint32 la_pick_cur2_fill = 0x00006000;   //v1.01j4: its colour (8 ch blue, 16 ch purple)
static uint32 la_pick_cur_fill  = 0x00006000;   //v1.01j5: colour of the chosen item (Record length teal)

static uint32 la_button_at(uint32 x, uint32 y);

static uint32 la_pick_close = 0;        //v1.01k7: 1 = a Close button at the left
static uint32 la_pick_chan  = 0;        //v1.01l2: 1 = item i is channel i, drawn in its colour (Trigger channel)
static uint32 la_pick_cc    = 0;        //v1.01l5: 1 = Cancel (dark red) at the left, Close at the right (Dusan)
static uint32 la_pick_dy    = 0;        //v1.01l5: the items this much lower (Trigger channel)
#define LA_PICK_CLOSED  (-2)            //v1.01l5: Close (la_pick_cc): the list closes, the state stays
#define LA_PICK_CANCEL  (-3)            //v1.01l5: Cancel (la_pick_cc): the caller restores the state from before the list
#define LA_CANCEL_F     0x00500000      //v1.01l5: Cancel fill, darker than None in Inputs

LA_NOINLINE static int32 la_pick2(const char *title, uint32 n, uint32 cols, uint32 current, LA_ITEM_OK ok, LA_ITEM_TEXT text)
{
  uint32 rows = (n + cols - 1) / cols;
  uint32 cw   = 760 / cols;
  uint32 ch   = 340 / rows;
  uint32 i, x, y, fill, tc, b, en;
  char   t1[40], t2[40];

  if(ch > 56)
    ch = 56;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(0x00101010);
  display_fill_rect(0, LA_INFO_Y, 799, 479 - LA_INFO_Y);
  display_set_fg_color(0x00606060);
  display_draw_rect(4, LA_INFO_Y + 2, 791, 479 - LA_INFO_Y - 4);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(20, LA_INFO_Y + 10, (int8 *)title);

  for(i = 0; i < n; i++)
  {
    x = 20 + ((i % cols) * cw);
#if 0 //v1.01l5: + la_pick_dy
    y = LA_INFO_Y + 36 + ((i / cols) * ch);
#endif
    y = LA_INFO_Y + 36 + la_pick_dy + ((i / cols) * ch);     //v1.01l5

    t1[0] = 0;
    t2[0] = 0;
    text(i, t1, t2);

    en   = ok ? ok(i) : 1;
#if 0 //v1.01j4: 8 ch / 16 ch in their own colours, the second line centred
    fill = ((i == current) || (i == la_pick_cur2)) ? 0x00006000 : 0x00303030;     //v1.01j3: + a second chosen item (8/16 ch)
    tc   = en ? WHITE_COLOR : 0x00606060;

    la_button(x, y, cw - 8, ch - 8, t1, fill, tc);

    if(t2[0])
    {
      display_set_font(&font_0);
      display_set_fg_color(en ? 0x00A0A0A0 : 0x00606060);
      display_text(x + 6, y + ch - 26, (int8 *)t2);
    }
#endif
    fill = (i == current) ? la_pick_cur_fill : (i == la_pick_cur2) ? la_pick_cur2_fill : 0x00303030;     //v1.01j5: la_pick_cur_fill
    tc   = en ? WHITE_COLOR : 0x00606060;

    if(la_pick_chan)
      la_chan_btn(x, y, cw - 8, ch - 8, t1, t2, i, i == current);     //v1.01l2: in the colour of the channel
    else if(!t2[0])
      la_button(x, y, cw - 8, ch - 8, t1, fill, tc);
    else
    {
      //Two lines, both centred
      uint32 h = ch - 8, ty = y + ((h > 33) ? ((h - 33) / 2) : 0);

      la_button(x, y, cw - 8, h, "", fill, tc);
      display_set_font(&font_3);
      display_set_fg_color(tc);
      display_text(x + (((cw - 8) > la_text_w(t1)) ? (((cw - 8) - la_text_w(t1)) / 2) : 0), ty, (int8 *)t1);
      display_set_font(&font_0);
      display_set_fg_color(en ? 0x00B0B0B0 : 0x00606060);
      display_text(x + (((cw - 8) > (la_len(t2) * 8)) ? (((cw - 8) - (la_len(t2) * 8)) / 2) : 0), ty + 17, (int8 *)t2);
    }
  }

#if 0 //v1.01l5: la_pick_cc: Cancel at the left, Close at the right
  la_button(680, 430, 100, 38, "Cancel", 0x00505050, WHITE_COLOR);

  //v1.01k7: Close at the left (rate list: it stays open after 8 / 16 ch, Shown); a tap there is outside the items
  if(la_pick_close)
    la_button(20, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);
#endif
  if(la_pick_cc)
  {
    la_button(20, 430, 100, 38, "Cancel", LA_CANCEL_F, WHITE_COLOR);     //v1.01l5
    la_button(680, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);
  }
  else
  {
    la_button(680, 430, 100, 38, "Cancel", 0x00505050, WHITE_COLOR);

    //v1.01k7: Close at the left (rate list: it stays open after 8 / 16 ch, Shown); a tap there is outside the items
    if(la_pick_close)
      la_button(20, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);
  }

  la_show(0, LA_INFO_Y, 800, 480 - LA_INFO_Y);

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    tp_i2c_wait_for_touch_release();

    //A button at the top
    if(y < LA_INFO_Y)
    {
      b = la_button_at(x, y);

      if(b != 0xFF)
        return(LA_PICK_BTN + b);

      continue;
    }

    //v1.01l5: Cancel at the left, Close at the right
    if(la_pick_cc && (y >= 426))
    {
      if(x < 130)
        return(LA_PICK_CANCEL);

      if(x >= 676)
        return(LA_PICK_CLOSED);
    }

#if 0 //v1.01l5: + la_pick_dy
    //Cancel, or outside the items
    if(((x >= 680) && (y >= 426)) || (x < 20) || (y < (LA_INFO_Y + 36)) || (((x - 20) / cw) >= cols))
      return(-1);

    i = (((y - (LA_INFO_Y + 36)) / ch) * cols) + ((x - 20) / cw);
#endif
    //Cancel, or outside the items
    if(((x >= 680) && (y >= 426)) || (x < 20) || (y < (LA_INFO_Y + 36 + la_pick_dy)) || (((x - 20) / cw) >= cols))
      return(-1);

    i = (((y - (LA_INFO_Y + 36 + la_pick_dy)) / ch) * cols) + ((x - 20) / cw);     //v1.01l5

    if(i >= n)
      return(-1);

    if(!ok || ok(i))
      return((int32)i);
  }
}

#if 0 //v1.01j2: MSa/s, + 8 / 16 ch items
static void la_rate_text(uint32 i, char *t1, char *t2)
{
  la_cat_rate(t1, la_rates[i]);
  (void)t2;
}

static void la_size_text(uint32 i, char *t1, char *t2)
{
  char *p = la_cat_count(t1, la_sizes[i]);

  la_cat(p, " samples");
  la_cat_time(t2, (float)la_sizes[i] / (float)la_rates[la_rate_i]);
}
#endif
//v1.01j2: rate list: the rates, then "8 channels" and "16 channels"
static void la_rate_text(uint32 i, char *t1, char *t2)
{
  if(i < LA_RATES)
    la_cat_rate(t1, la_rates[i]);
  //v1.01j5: shown channels
  else if(i == (LA_RATES + 2))
  {
    la_cat(t1, "Shown");

    if(la_show_n)
      la_cat(la_catu(t2, la_show_n), " channels");
    else
      la_cat(t2, "all channels");
  }
  else
  {
    la_cat(t1, (i == LA_RATES) ? "8 channels" : "16 channels");

#if 0 //v1.01j3: shown green (la_pick_cur2) instead
    if(la_wide == (i - LA_RATES))
      la_cat(t2, "chosen");
#endif
  }
}

static uint32 la_rate_ok(uint32 i)
{
  if(i < LA_RATES)
    return(!(la_wide && (i > LA_RATE_12M)));

  if(i == (LA_RATES + 1))
    return(!la_dev || la_dev->wide);

  return(1);
}

//v1.01j5: shown channels list: all, 1 .. 16
static void la_shown_text(uint32 i, char *t1, char *t2)
{
  if(!i)
    la_cat(t1, "all");
  else
  {
    la_catu(t1, i);
    la_catu(la_cat(t2, "D0 .. D"), i - 1);
  }
}

//Length list: "4M samples", "4194304 = 4.2 s @ 1MSa/s"
static void la_size_text(uint32 i, char *t1, char *t2)
{
  char *p = la_cat_count(t1, la_sizes[i]);

  la_cat(p, " samples");
  p = la_catu(t2, la_sizes[i]);
  p = la_cat(p, " = ");
  p = la_cat_time(p, (float)la_sizes[i] / (float)la_rates[la_rate_i]);
  p = la_cat(p, " @ ");
  la_cat_rate(p, la_rates[la_rate_i]);
}

static uint32 la_size_ok(uint32 i)
{
  return(la_size_bytes(i) <= la_buf_size);
}

//Channel list (Decoder, Trigger): "none", then D0 .. with the pin name (from the j1 code above, now outside the #if 0)
static uint32 la_pick_nch = 16;

static void la_chan_text(uint32 i, char *t1, char *t2)
{
  if(i == 0)
  {
    la_cat(t1, "none");
    return;
  }

  t1[0] = 'D';
  la_catu(t1 + 1, i - 1);

#if 0 //v1.01j5: CH0 = D0 and the FX2 pin
  //The pin name on the analyzer
  if(la_dev && (la_dev->vid == 0x0925))
    la_catu(la_cat(t2, "CH"), i);
  else if(la_dev && (la_dev->vid != 0x08A9))
    la_catu(la_cat(t2, (i <= 8) ? "PB" : "PD"), (i - 1) & 7);
#endif
  {
    char *q = la_catu(la_cat(t2, "CH"), i - 1);

    la_catu(la_cat(q, (i <= 8) ? "  PB" : "  PD"), (i - 1) & 7);
  }
}

//v1.01j6: a row of format buttons: the name, then HEX, 0x, DEC, BIN (the chosen one in the colour)
#define LA_FR_X          420              //= LA_DW_SET_X (defined further down)
#if 0 //v1.01j7: HEX, DEC, BIN as the scope + a 0x switch (for the labels on the traces)
static void la_fmt_row(uint32 y, const char *name, uint32 fmt, uint32 color, uint32 on)
{
  static const char *const f[4] = { "HEX", "0x", "DEC", "BIN" };
  uint32 i;

  if(!on)
    return;

  display_set_font(&font_3);
  display_set_fg_color(color);
  display_text(LA_FR_X, y + 12, (int8 *)name);

  for(i = 0; i < 4; i++)
    la_button(LA_FR_X + 52 + (i * 42), y, 40, 40, f[i], (fmt == i) ? color : 0x00303030, (fmt == i) ? BLACK_COLOR : WHITE_COLOR);
}
#endif
static const uint8 la_fmt_of_btn[4] = { 0xFF, 0, 2, 3 };     //(0x switch), HEX, DEC, BIN

static void la_fmt_row(uint32 y, const char *name, uint32 fmt, uint32 color, uint32 on)
{
  static const char *const f[4] = { "0x", "HEX", "DEC", "BIN" };
  uint32 i, sel, fg;
  uint32 ox = (name[0] == 'D') ? la_hex0x : la_hex0x_addr;     //Data and Addr / PID have their own 0x

  if(!on)
    return;

  display_set_font(&font_3);
  display_set_fg_color(color);
  display_text(LA_FR_X, y + 12, (int8 *)name);

  for(i = 0; i < 4; i++)
  {
    //0x only with HEX: else dimmed
    sel = (i > 0) ? (fmt == la_fmt_of_btn[i]) : ((fmt == 0) && ox);
    fg  = sel ? BLACK_COLOR : ((i == 0) && (fmt != 0)) ? 0x00707070 : WHITE_COLOR;
    la_button(LA_FR_X + 52 + (i * 42), y, 40, 40, f[i], sel ? color : 0x00303030, fg);
  }
}

//v1.01j7: the next format of a List button: HEX -> DEC -> BIN -> HEX
static uint32 la_fmt_next(uint32 f)
{
  return((f == 0) ? 2 : (f == 2) ? 3 : 0);
}

static void la_linbaud_text(uint32 i, char *t1, char *t2)
{
  la_catu(t1, la_lin_bauds[i]);
  (void)t2;
}

static void la_canbaud_text(uint32 i, char *t1, char *t2)
{
  la_cat(la_catu(t1, la_can_bauds[i] / 1000), " kbit/s");
  (void)t2;
}

//v1.01j3: UART baud list
static void la_baud_text(uint32 i, char *t1, char *t2)
{
  if(la_uart_bauds[i])
    la_catu(t1, la_uart_bauds[i]);
  else
    la_cat(t1, "Auto");

  (void)t2;
}

//v1.01j2: trigger channel list (no "none")
static void la_trig_chan_text(uint32 i, char *t1, char *t2)
{
  la_chan_text(i + 1, t1, t2);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Decoder window: the protocol and the channels of its signals (the decoding of the record follows in the next version)

#define LA_DW_PROTO_Y    84
#define LA_DW_SIG_Y      150
#define LA_DW_SIG_H      56
#define LA_DW_SET_X      420              //v1.01j3: column of the protocol settings

LA_NOINLINE static void la_decoder_draw(void)
{
  uint32 p, s, n = la_proto_signals(la_proto);
  char   t[24], t2[24], *q;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(0x00101010);
  display_fill_rect(0, LA_INFO_Y, 799, 479 - LA_INFO_Y);
  display_set_fg_color(0x00606060);
  display_draw_rect(4, LA_INFO_Y + 2, 791, 479 - LA_INFO_Y - 4);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(20, LA_INFO_Y + 10, (int8 *)"Decoder: protocol and the channels of its signals");

#if 0 //v1.01k9: as the decoder buttons of the scope (decoder.c ~16912: chosen in the protocol colour with black text, else MIDLEGREY)
  for(p = 0; p < LA_PROTOCOLS; p++)
    la_button(10 + (p * 87), LA_DW_PROTO_Y, 83, 40, la_proto_name(p), (p == la_proto) ? 0x00006000 : 0x00303030, WHITE_COLOR);
#endif
  for(p = 0; p < LA_PROTOCOLS; p++)
    la_button(10 + (p * 87), LA_DW_PROTO_Y, 83, 40, la_proto_name(p), (p == la_proto) ? la_proto_color(p) : MIDLEGREY_COLOR,
              (p == la_proto) ? BLACK_COLOR : WHITE_COLOR);

  for(s = 0; s < n; s++)
  {
    uint32 y = LA_DW_SIG_Y + (s * LA_DW_SIG_H);
    uint32 ch = la_map[la_proto][s];

    display_set_font(&font_3);
    display_set_fg_color(WHITE_COLOR);
    display_text(40, y + 12, (int8 *)la_signal_name(la_proto, s));

    if(ch == LA_NONE)
      la_button(160, y, 220, 40, "none", 0x00303030, 0x00A0A0A0);
    else
    {
      t2[0] = 0;
      la_chan_text(ch + 1, t, t2);

      if(t2[0])
      {
        q = t + la_len(t);
        q = la_cat(q, "  (");
        q = la_cat(q, t2);
        la_cat(q, ")");
      }

      la_button(160, y, 220, 40, t, 0x00303030, la_chc(ch));
    }
  }

  //v1.01j3: decoding on / off and the settings of the protocol (right column)
  la_button(LA_DW_SET_X, LA_DW_SIG_Y, 220, 40, la_dec_on ? "Decoding: On" : "Decoding: Off", la_dec_on ? 0x00006000 : 0x00303030,
            WHITE_COLOR);

  if(la_proto == LA_PROTO_UART)
  {
    static const char *const pars[3] = { "Parity: none", "Parity: even", "Parity: odd" };
    uint32 b = la_uart_bauds[la_uart_baud % LA_UART_BAUDS];

    q = la_cat(t, "Baud: ");

    if(b)
      la_catu(q, b);
    else
      la_cat(q, "Auto");

    la_button(LA_DW_SET_X, LA_DW_SIG_Y + LA_DW_SIG_H, 220, 40, t, 0x00303030, WHITE_COLOR);
    la_button(LA_DW_SET_X, LA_DW_SIG_Y + (2 * LA_DW_SIG_H), 220, 40, pars[la_uart_par % 3], 0x00303030, WHITE_COLOR);
  }
  else if(la_proto == LA_PROTO_SPI)
  {
    q = la_cat(t, "Mode ");
    q = la_catu(q, la_spi_mode);
    la_cat(q, (la_spi_mode & 2) ? " (CPOL 1, " : " (CPOL 0, ");
    la_cat(t + la_len(t), (la_spi_mode & 1) ? "CPHA 1)" : "CPHA 0)");
    la_button(LA_DW_SET_X, LA_DW_SIG_Y + LA_DW_SIG_H, 220, 40, t, 0x00303030, WHITE_COLOR);
    la_button(LA_DW_SET_X, LA_DW_SIG_Y + (2 * LA_DW_SIG_H), 220, 40, la_spi_lsb ? "LSB first" : "MSB first", 0x00303030, WHITE_COLOR);
  }

#if 0 //v1.01j6: separate buttons for the address and the data format (as the scope's decoder)
  //v1.01j5: format of the values (as the scope: HEX, 0xHEX, DEC, BIN)
  if(LA_PROTO_DECODED(la_proto))
  {
    static const char *const fmts[4] = { "Data: HEX", "Data: 0xHEX", "Data: DEC", "Data: BIN" };

    la_button(LA_DW_SET_X, LA_DW_SIG_Y + (3 * LA_DW_SIG_H), 220, 40, fmts[la_fmt & 3], 0x00303030, WHITE_COLOR);
  }
#endif
  //v1.01j6: LIN baud, CAN bit rate (row 1)
  if(la_proto == LA_PROTO_LIN)
  {
    la_cat(la_catu(la_cat(t, "Baud: "), la_lin_bauds[la_lin_baud % LA_LIN_BAUDS]), "");
    la_button(LA_DW_SET_X, LA_DW_SIG_Y + LA_DW_SIG_H, 220, 40, t, 0x00303030, WHITE_COLOR);
  }
  else if(la_proto == LA_PROTO_CAN)
  {
    la_cat(la_catu(la_cat(t, "Bit rate: "), la_can_bauds[la_can_baud % LA_CAN_BAUDS] / 1000), " kbit/s");
    la_button(LA_DW_SET_X, LA_DW_SIG_Y + LA_DW_SIG_H, 220, 40, t, 0x00303030, WHITE_COLOR);
  }
  else if(la_proto == LA_PROTO_IR)
  {
    display_set_font(&font_0);
    display_set_fg_color(0x00A0A0A0);
    display_text(LA_DW_SET_X, LA_DW_SIG_Y + LA_DW_SIG_H + 12, (int8 *)"NEC (receiver output, active low)");
  }

  //v1.01j6: formats: Addr (I2C address, CAN / IR ID) in row 2, Data in row 3: HEX, 0x, DEC, BIN side by side
  la_fmt_row(LA_DW_SIG_Y + (2 * LA_DW_SIG_H), (la_proto == LA_PROTO_LIN) ? "PID" : "Addr", la_fmt_addr, ORANGE_COLOR,
             (la_proto == LA_PROTO_I2C) || (la_proto == LA_PROTO_CAN) || (la_proto == LA_PROTO_IR) || (la_proto == LA_PROTO_LIN));
  la_fmt_row(LA_DW_SIG_Y + (3 * LA_DW_SIG_H), "Data", la_fmt, 0x0060B0FF, 1);

  if(!LA_PROTO_DECODED(la_proto))
  {
    display_set_font(&font_0);
    display_set_fg_color(ORANGE_COLOR);
    display_text(LA_DW_SET_X, LA_DW_SIG_Y + LA_DW_SIG_H + 10, (int8 *)"Not decoded yet in the analyzer");
    display_text(LA_DW_SET_X, LA_DW_SIG_Y + LA_DW_SIG_H + 28, (int8 *)"(I2C, UART, SPI are)");
  }

  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
#if 0 //v1.01j3: decoding is there now
  display_text(20, 400, (int8 *)"Tap a protocol, then the channel of each signal. The decoding of the record follows in j2.");
#endif
#if 0 //v1.01j4: two lines (the text went past the screen)
  display_text(20, 400, (int8 *)"Tap a protocol, then the channel of each signal. The record is decoded at Close and after each Capture.");
#endif
#if 0 //v1.01j5: 4 px more between the lines
  display_text(20, 392, (int8 *)"Tap a protocol, then the channel of each signal.");
  display_text(20, 408, (int8 *)"The record is decoded at Close and after each Capture.");
#endif
#if 0 //v1.01l6: Cancel at the left, the lines higher
  display_text(20, 390, (int8 *)"Tap a protocol, then the channel of each signal.");
  display_text(20, 410, (int8 *)"The record is decoded at Close and after each Capture.");

  la_button(680, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);
  la_show(0, LA_INFO_Y, 800, 480 - LA_INFO_Y);
#endif
  display_text(20, 390, (int8 *)"Tap a protocol, then the channel of each signal.");
  display_text(20, 408, (int8 *)"The record is decoded at Close (when changed) and after each Capture.");

  la_button(20, 430, 100, 38, "Cancel", LA_CANCEL_F, WHITE_COLOR);     //v1.01l6: the settings from before the window
  la_button(680, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);

  //v1.01l6: the Decoder button at the top shows the protocol at once (as the Trigger window)
  la_draw_buttons(0xFF);
  la_show(0, 0, 800, 480);
}

//v1.01l6: the decoder settings (Cancel restores them, Close decodes only when they changed)
typedef struct
{
  uint32 proto, dec_on, uart_baud, uart_par, spi_mode, spi_lsb, lin_baud, can_baud, fmt, fmt_addr, hex0x, hex0x_addr;
  uint8  map[LA_PROTOCOLS][LA_SIGNALS];
} LA_DEC_SET;

static void la_dec_get(LA_DEC_SET *d)
{
  uint32 p, s;

  d->proto = la_proto;         d->dec_on   = la_dec_on;
  d->uart_baud = la_uart_baud; d->uart_par = la_uart_par;
  d->spi_mode = la_spi_mode;   d->spi_lsb  = la_spi_lsb;
  d->lin_baud = la_lin_baud;   d->can_baud = la_can_baud;
  d->fmt = la_fmt;             d->fmt_addr = la_fmt_addr;
  d->hex0x = la_hex0x;         d->hex0x_addr = la_hex0x_addr;

  for(p = 0; p < LA_PROTOCOLS; p++)
    for(s = 0; s < LA_SIGNALS; s++)
      d->map[p][s] = la_map[p][s];
}

static void la_dec_put(const LA_DEC_SET *d)
{
  uint32 p, s;

  la_proto = d->proto;         la_dec_on   = d->dec_on;
  la_uart_baud = d->uart_baud; la_uart_par = d->uart_par;
  la_spi_mode = d->spi_mode;   la_spi_lsb  = d->spi_lsb;
  la_lin_baud = d->lin_baud;   la_can_baud = d->can_baud;
  la_fmt = d->fmt;             la_fmt_addr = d->fmt_addr;
  la_hex0x = d->hex0x;         la_hex0x_addr = d->hex0x_addr;

  for(p = 0; p < LA_PROTOCOLS; p++)
    for(s = 0; s < LA_SIGNALS; s++)
      la_map[p][s] = d->map[p][s];
}

static uint32 la_dec_same(const LA_DEC_SET *a, const LA_DEC_SET *b)
{
  uint32 p, s;

  if((a->proto != b->proto) || (a->dec_on != b->dec_on) || (a->uart_baud != b->uart_baud) || (a->uart_par != b->uart_par) ||
     (a->spi_mode != b->spi_mode) || (a->spi_lsb != b->spi_lsb) || (a->lin_baud != b->lin_baud) || (a->can_baud != b->can_baud) ||
     (a->fmt != b->fmt) || (a->fmt_addr != b->fmt_addr) || (a->hex0x != b->hex0x) || (a->hex0x_addr != b->hex0x_addr))
    return(0);

  for(p = 0; p < LA_PROTOCOLS; p++)
    for(s = 0; s < LA_SIGNALS; s++)
      if(a->map[p][s] != b->map[p][s])
        return(0);

  return(1);
}

#if 0 //v1.01j4: returns a button at the top that was tapped (the page runs it next)
LA_NOINLINE static void la_decoder_window(void)
#endif
LA_NOINLINE static uint32 la_decoder_window(void)
{
  uint32 next = 0xFF;
  uint32 x, y, p, s;
  int32  r;
  LA_DEC_SET old, now;     //v1.01l6

  la_dec_get(&old);
  la_decoder_draw();
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    tp_i2c_wait_for_touch_release();

    //v1.01j4: a button at the top closes the window and runs next
    if(y < LA_INFO_Y)
    {
      next = la_button_at(x, y);

      if(next != 0xFF)
        break;

      continue;
    }

    //Close
    if((x >= 680) && (y >= 426))
      break;

    //v1.01l6: Cancel: the settings from before the window, no new decoding
    if((x < 130) && (y >= 426))
    {
      la_dec_put(&old);
      la_settings_save();     //writes nothing when the same as stored
      return(0xFF);
    }

    //Protocol
    if((y >= LA_DW_PROTO_Y) && (y < (LA_DW_PROTO_Y + 40)) && (x >= 10))
    {
      p = (x - 10) / 87;

      if(p < LA_PROTOCOLS)
      {
        la_proto = p;
        la_decoder_draw();
      }

      continue;
    }

    //Channel of a signal
    if((x >= 160) && (x < 380) && (y >= LA_DW_SIG_Y))
    {
      s = (y - LA_DW_SIG_Y) / LA_DW_SIG_H;

      if(s < la_proto_signals(la_proto))
      {
        la_pick_nch = la_dev_channels();

#if 0 //v1.01j2: la_pick2
        r = la_pick("Channel of the signal", 1 + la_pick_nch, 6, (la_map[la_proto][s] == LA_NONE) ? 0 : (la_map[la_proto][s] + 1),
                    1 + la_pick_nch, la_chan_text);
#endif
        r = la_pick2("Channel of the signal", 1 + la_pick_nch, 6, (la_map[la_proto][s] == LA_NONE) ? 0 : (la_map[la_proto][s] + 1),
                     0, la_chan_text);

        if(r >= LA_PICK_BTN)
          r = -1;

        if(r == 0)
          la_map[la_proto][s] = LA_NONE;
        else if(r > 0)
          la_map[la_proto][s] = r - 1;

        la_decoder_draw();
      }
    }

    //v1.01j3: settings column
    if((x >= LA_DW_SET_X) && (x < (LA_DW_SET_X + 220)) && (y >= LA_DW_SIG_Y))
    {
      s = (y - LA_DW_SIG_Y) / LA_DW_SIG_H;

      if(s == 0)
        la_dec_on ^= 1;
      else if((s == 1) && (la_proto == LA_PROTO_UART))
      {
        r = la_pick2("UART baud rate (Auto: from the shortest pulse)", LA_UART_BAUDS, 4, la_uart_baud, 0, la_baud_text);

        if((r >= 0) && (r < LA_UART_BAUDS))
          la_uart_baud = r;
      }
      else if((s == 2) && (la_proto == LA_PROTO_UART))
        la_uart_par = (la_uart_par + 1) % 3;
      else if((s == 1) && (la_proto == LA_PROTO_SPI))
        la_spi_mode = (la_spi_mode + 1) & 3;
      else if((s == 2) && (la_proto == LA_PROTO_SPI))
        la_spi_lsb ^= 1;
#if 0 //v1.01j6: the format buttons
      else if((s == 3) && LA_PROTO_DECODED(la_proto))     //v1.01j5
        la_fmt = (la_fmt + 1) & 3;
#endif
      else if((s == 1) && (la_proto == LA_PROTO_LIN))
      {
        r = la_pick2("LIN baud rate", LA_LIN_BAUDS, 5, la_lin_baud, 0, la_linbaud_text);

        if((r >= 0) && (r < LA_LIN_BAUDS))
          la_lin_baud = r;
      }
      else if((s == 1) && (la_proto == LA_PROTO_CAN))
      {
        r = la_pick2("CAN bit rate", LA_CAN_BAUDS, 3, la_can_baud, 0, la_canbaud_text);

        if((r >= 0) && (r < LA_CAN_BAUDS))
          la_can_baud = r;
      }
      else if(((s == 2) && ((la_proto == LA_PROTO_I2C) || (la_proto == LA_PROTO_CAN) || (la_proto == LA_PROTO_IR) || (la_proto == LA_PROTO_LIN))) || (s == 3))
      {
        //0x, HEX, DEC, BIN: four buttons after the name
        uint32 c = (x - LA_DW_SET_X);

        if(c >= 52)
        {
          c = (c - 52) / 42;

#if 0 //v1.01j7: HEX, DEC, BIN, 0x
          if(c < 4)
          {
            if(s == 2)
              la_fmt_addr = c;
            else
              la_fmt = c;
          }
#endif
          if(c == 0)
          {
            //0x: only with HEX in the same row
            if(s == 2)
            {
              if(la_fmt_addr == 0)
                la_hex0x_addr ^= 1;
            }
            else if(la_fmt == 0)
              la_hex0x ^= 1;
          }
          else if(c < 4)
          {
            if(s == 2)
              la_fmt_addr = la_fmt_of_btn[c];
            else
              la_fmt = la_fmt_of_btn[c];
          }
        }
      }

      la_decoder_draw();
    }
  }

  la_settings_save();

#if 0 //v1.01l6: only when the settings changed (16 M samples: about 0.5 s each time)
  //v1.01j3: decode the record with the new settings
  la_busy("Decoding ...");
  la_decode();
#endif
  la_dec_get(&now);

  if(!la_dec_same(&old, &now))
  {
    la_busy("Decoding ...");
    la_decode();
  }

  return(next);     //v1.01j4
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01j2: Trigger window: Off / Edge / Pattern, channel and edge, pattern X / 0 / 1 per channel, pre-trigger, wait

//v1.01j5: colours of the groups (fill of the chosen button, text of the name)
#define LA_TG_MODE_F    0x00006000
#define LA_TG_MODE_T    0x0060E060
#define LA_TG_EDGE_F    0x00104890
#define LA_TG_EDGE_T    0x0060A0FF
#define LA_TG_PAT_T     0x00FFB040
#define LA_TG_PRE_F     0x00602080
#define LA_TG_PRE_T     0x00C080FF
#define LA_TG_WAIT_F    0x00004848
#define LA_TG_WAIT_T    0x0040D0D0

//v1.01j6 (Dusan): Mode Off red, Edge green, Pattern orange; Rising red, Falling blue, Both green
static const uint32 la_tg_mode_fill[3] = { 0x00A02020, 0x00006000, 0x00A06000 };
static const uint32 la_tg_edge_fill[3] = { 0x00A02020, 0x00104890, 0x00006000 };

#if 0 //v1.01l3: the Pattern window (la_pattern_window) instead of the 0 / 1 / X menu
static void la_pat_text(uint32 i, char *t1, char *t2)
{
  la_cat(t1, (i == 0) ? "0" : (i == 1) ? "1" : "X");
  la_cat(t2, (i == 0) ? "low" : (i == 1) ? "high" : "any");
}
#endif

#define LA_TW_MODE_Y    84
#define LA_TW_EDGE_Y    140
#define LA_TW_PAT_Y     196
#define LA_TW_PRE_Y     300
#define LA_TW_WAIT_Y    350
#define LA_TW_X         130
#define LA_TW_PW        70              //v1.01l2: Pre-trigger, Wait max, Delay buttons as wide as the narrower "no limit" (Dusan)
#define LA_TW_PP        76              //v1.01l2: their pitch
#if 0 //v1.01l3: Repeat and Center T as wide as 2 buttons of the Pre-trigger row, at its right end (Dusan)
#define LA_TW_REP_X     472             //v1.01l2: Repeat at the right (its right edge = the end of the Pre-trigger row)
#define LA_TW_REP_W     130
#define LA_TW_CTT_X     380             //v1.01l2: Capture to trigger in the Mode row, to the end of the Pre-trigger row
#define LA_TW_CTT_W     222
#endif
#define LA_TW_REP_X     (6 * LA_TW_PP)            //v1.01l3: above it the Pre-trigger buttons 90 % and 95 %
#define LA_TW_REP_W     (LA_TW_PP + LA_TW_PW)
#if 0 //v1.01l4: the right edge as the Pattern row (D7 X), Dusan
#define LA_TW_CTT_X     LA_TW_REP_X               //v1.01l3: Center T (was Capture to trigger) above Repeat
#endif
#define LA_TW_CTT_W     LA_TW_REP_W
#define LA_TW_CTT_X     ((7 * 82) + 76 - LA_TW_CTT_W)     //v1.01l4

//v1.01l2: a small edge mark 16 x 13 px: low line, the edge with an arrow, high line (falling the other way; both: rising
//and falling, 26 px)
static void la_edge_mark(uint32 x, uint32 y, uint32 edge, uint32 color)
{
  uint32 xm, ym = y + 6, rise, k, n = (edge == LA_EDGE_BOTH) ? 2 : 1;

  display_set_fg_color(color);

  for(k = 0; k < n; k++)
  {
    rise = (edge == LA_EDGE_BOTH) ? (k == 0) : (edge == LA_EDGE_RISE);
    xm   = x + 6 + (k * 10);

    if(k == 0)
      display_draw_horz_line(rise ? (y + 12) : y, x, xm);

    display_draw_vert_line(xm, y, y + 12);
    display_draw_vert_line(xm + 1, y, y + 12);
    display_draw_horz_line(rise ? y : (y + 12), xm, xm + ((n == 2) && (k == 0) ? 10 : 8));

    if(rise)
    {
      display_draw_line(xm - 3, ym + 1, xm, ym - 2);
      display_draw_line(xm + 4, ym + 1, xm + 1, ym - 2);
    }
    else
    {
      display_draw_line(xm - 3, ym - 1, xm, ym + 2);
      display_draw_line(xm + 4, ym - 1, xm + 1, ym + 2);
    }
  }
}

//v1.01l2: an edge button: the text and the edge mark, both centred
static void la_edge_button(uint32 x, uint32 y, uint32 w, uint32 h, const char *t, uint32 edge, uint32 fill, uint32 tc)
{
  uint32 mw = (edge == LA_EDGE_BOTH) ? 26 : 16, tw, x0;

  la_button(x, y, w, h, "", fill, tc);
  display_set_font(&font_3);
  tw = la_text_w(t);
  x0 = x + ((w > (tw + 6 + mw)) ? ((w - (tw + 6 + mw)) / 2) : 0);
  display_set_fg_color(tc);
  display_text(x0, y + ((h - font_3.height) / 2), (int8 *)t);
  la_edge_mark(x0 + tw + 6, y + ((h - 13) / 2), edge, tc);
}

//v1.01l3: Pattern window of 8 channels (g = 0: D0..D7, 1: D8..D15): the channels one under the other in their Inputs
//colours, next to each Low / Any / High, Close at the bottom left (Dusan)
#define LA_PW_Y         84
#define LA_PW_ROW       43
#define LA_PW_OPT_X     180
#define LA_PW_OPT_W     100

static const uint32 la_pw_fill[3] = { 0x003C64B4, 0x00505050, 0x00B44040 };     //v1.01l4: chosen Low light blue, Any grey, High light red

LA_NOINLINE static void la_pattern_draw(uint32 g)
{
  static const char *const opts[3] = { "Low", "Any", "High" };
  uint32 k, o, ch, bit, sel, y;
  char   t[24], *q;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(0x00101010);
  display_fill_rect(0, LA_INFO_Y, 799, 479 - LA_INFO_Y);
  display_set_fg_color(0x00606060);
  display_draw_rect(4, LA_INFO_Y + 2, 791, 479 - LA_INFO_Y - 4);

  display_set_font(&font_3);
  display_set_fg_color(LA_TG_PAT_T);
  display_text(20, LA_INFO_Y + 10, (int8 *)((g == 0) ? "Pattern: D0 .. D7" : "Pattern: D8 .. D15"));

  for(k = 0; k < 8; k++)
  {
    ch  = (g * 8) + k;
    bit = 1 << ch;
    y   = LA_PW_Y + (k * LA_PW_ROW);
    sel = !(la_trig_mask & bit) ? 1 : (la_trig_value & bit) ? 2 : 0;     //0 Low, 1 Any, 2 High

    q = la_catu(la_cat(t, "D"), ch);
    la_cat(q, (sel == 1) ? "  X" : (sel == 2) ? "  1" : "  0");
    la_chan_btn(20, y, 140, LA_PW_ROW - 5, t, "", ch, sel != 1);

#if 0 //v1.01l4: chosen Low light blue, High light red, Any grey (Dusan)
    for(o = 0; o < 3; o++)
      la_button(LA_PW_OPT_X + (o * (LA_PW_OPT_W + 10)), y, LA_PW_OPT_W, LA_PW_ROW - 5, opts[o],
                (o == sel) ? ((o == 1) ? 0x00505050 : 0x00704000) : 0x00303030, WHITE_COLOR);
#endif
    for(o = 0; o < 3; o++)
      la_button(LA_PW_OPT_X + (o * (LA_PW_OPT_W + 10)), y, LA_PW_OPT_W, LA_PW_ROW - 5, opts[o],
                (o == sel) ? la_pw_fill[o] : 0x00303030, WHITE_COLOR);     //v1.01l4
  }

  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
#if 0 //v1.01l4: centred between the Low / Any / High buttons and the right edge of the window (it touched the edge)
  display_text(540, LA_PW_Y + 10, (int8 *)"All channels set to Low or");
  display_text(540, LA_PW_Y + 26, (int8 *)"High must match at once.");
  display_text(540, LA_PW_Y + 42, (int8 *)"Any: the channel does not count.");
#endif
  {
    static const char *const hl[3] = { "All channels set to Low or", "High must match at once.", "Any: the channel does not count." };
    uint32 cx = (LA_PW_OPT_X + (3 * (LA_PW_OPT_W + 10)) + 795) / 2;     //middle of the free part (font_0: 8 px per character)

    for(k = 0; k < 3; k++)
      display_text(cx - ((la_len(hl[k]) * 8) / 2), LA_PW_Y + 10 + (k * 16), (int8 *)hl[k]);
  }

#if 0 //v1.01l5: Close at the right, Cancel at the left in dark red (Dusan)
  la_button(20, 434, 100, 38, "Close", 0x00505050, WHITE_COLOR);
  la_button(680, 434, 100, 38, "Cancel", 0x00505050, WHITE_COLOR);     //v1.01l4: without the changes (Dusan)
#endif
  la_button(20, 434, 100, 38, "Cancel", LA_CANCEL_F, WHITE_COLOR);     //v1.01l5
  la_button(680, 434, 100, 38, "Close", 0x00505050, WHITE_COLOR);
  la_draw_buttons(0xFF);
  la_show(0, 0, 800, 480);
}

//Returns a top button that was tapped (0xFF none)
LA_NOINLINE static uint32 la_pattern_window(uint32 g)
{
  uint32 x, y, k, o, bit;
  uint32 old_mask = la_trig_mask, old_value = la_trig_value, old_mode = la_trig_mode;     //v1.01l4: for Cancel

  la_trig_mode = LA_TRIG_PATTERN;
  la_pattern_draw(g);
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    tp_i2c_wait_for_touch_release();

    if(y < LA_INFO_Y)
    {
      k = la_button_at(x, y);

      if(k != 0xFF)
        return(k);

      continue;
    }

#if 0 //v1.01l5: Close at the right, Cancel at the left
    if((x < 130) && (y >= 430))
      return(0xFF);

    //v1.01l4: Cancel: back to the pattern from before the window
    if((x >= 676) && (y >= 430))
#endif
    if((x >= 676) && (y >= 430))     //v1.01l5: Close
      return(0xFF);

    //v1.01l4: Cancel: back to the pattern from before the window (v1.01l5: at the left)
    if((x < 130) && (y >= 430))
    {
      la_trig_mask  = old_mask;
      la_trig_value = old_value;
      la_trig_mode  = old_mode;
      return(0xFF);
    }

    if((y < LA_PW_Y) || (x < LA_PW_OPT_X))
      continue;

    k = (y - LA_PW_Y) / LA_PW_ROW;
    o = (x - LA_PW_OPT_X) / (LA_PW_OPT_W + 10);

    if((k >= 8) || (o >= 3))
      continue;

    bit = 1 << ((g * 8) + k);

    if(o == 0)
    {
      la_trig_mask  |= bit;
      la_trig_value &= ~bit;
    }
    else if(o == 2)
    {
      la_trig_mask  |= bit;
      la_trig_value |= bit;
    }
    else
    {
      la_trig_mask  &= ~bit;
      la_trig_value &= ~bit;
    }

    la_pattern_draw(g);
  }
}

LA_NOINLINE static void la_trigger_draw(void)
{
  static const char *const modes[3] = { "Off", "Edge", "Pattern" };
  static const char *const edges[3] = { "Rising", "Falling", "Both" };
  uint32 i, nch = la_dev_channels(), bit, on;
  char   t[24], t2[24], *q;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(0x00101010);
  display_fill_rect(0, LA_INFO_Y, 799, 479 - LA_INFO_Y);
  display_set_fg_color(0x00606060);
  display_draw_rect(4, LA_INFO_Y + 2, 791, 479 - LA_INFO_Y - 4);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(20, LA_INFO_Y + 10, (int8 *)"Trigger");
#if 0 //v1.01j5: the names in the colours of their groups
  display_text(20, LA_TW_MODE_Y + 12, (int8 *)"Mode");
  display_text(20, LA_TW_EDGE_Y + 12, (int8 *)"Edge");
  display_text(20, LA_TW_PAT_Y + 10, (int8 *)"Pattern");
  display_text(20, LA_TW_PRE_Y + 12, (int8 *)"Pre-trigger");
  display_text(20, LA_TW_WAIT_Y + 12, (int8 *)"Wait max.");
#endif
  display_set_fg_color(LA_TG_MODE_T);
  display_text(20, LA_TW_MODE_Y + 12, (int8 *)"Mode");
  display_set_fg_color(LA_TG_EDGE_T);
  display_text(20, LA_TW_EDGE_Y + 12, (int8 *)"Edge");
  display_set_fg_color(LA_TG_PAT_T);
  display_text(20, LA_TW_PAT_Y + 10, (int8 *)"Pattern");
  display_set_fg_color(LA_TG_PRE_T);
  display_text(20, LA_TW_PRE_Y + 12, (int8 *)"Pre-trigger");
  display_set_fg_color(LA_TG_WAIT_T);
#if 0 //v1.01k5: Delay when the trigger is off
  display_text(20, LA_TW_WAIT_Y + 12, (int8 *)"Wait max.");
#endif
  display_text(20, LA_TW_WAIT_Y + 12, (int8 *)((la_trig_mode == LA_TRIG_OFF) ? "Delay" : "Wait max."));

  for(i = 0; i < 3; i++)
    la_button(LA_TW_X + (i * 110), LA_TW_MODE_Y, 100, 40, modes[i], (la_trig_mode == i) ? la_tg_mode_fill[i] : 0x00303030, WHITE_COLOR);     //v1.01j6: Off red, Edge green, Pattern orange

  //v1.01l2: after each capture the view on the trigger (the zoom stays), else where it was
#if 0 //v1.01l3: Center T (Dusan)
  la_button(LA_TW_X + LA_TW_CTT_X, LA_TW_MODE_Y, LA_TW_CTT_W, 40, "Capture to trigger", la_cap_to_trig ? 0x00006000 : 0x00303030, WHITE_COLOR);
#endif
  la_button(LA_TW_X + LA_TW_CTT_X, LA_TW_MODE_Y, LA_TW_CTT_W, 40, "Center T", la_cap_to_trig ? 0x00006000 : 0x00303030, WHITE_COLOR);     //v1.01l3

  //Edge: channel and direction
  on = (la_trig_mode == LA_TRIG_EDGE);
  t2[0] = 0;
  la_chan_text(la_trig_ch + 1, t, t2);

  if(t2[0])
  {
    q = la_cat(t + la_len(t), "  (");
    q = la_cat(q, t2);
    la_cat(q, ")");
  }

#if 0 //v1.01l2: in the colour of the channel, the edges with a mark (Dusan)
  la_button(LA_TW_X, LA_TW_EDGE_Y, 160, 40, t, 0x00303030, on ? la_chc(la_trig_ch) : 0x00606060);

  for(i = 0; i < 3; i++)
    la_button(LA_TW_X + 180 + (i * 110), LA_TW_EDGE_Y, 100, 40, edges[i], (on && (la_trig_edge == i)) ? la_tg_edge_fill[i] : 0x00303030,     //v1.01j6: Rising red, Falling blue, Both green
              on ? WHITE_COLOR : 0x00606060);
#endif
  la_chan_btn(LA_TW_X, LA_TW_EDGE_Y, 160, 40, t, "", la_trig_ch, on);     //v1.01l2

  for(i = 0; i < 3; i++)
    la_edge_button(LA_TW_X + 180 + (i * 110), LA_TW_EDGE_Y, 100, 40, edges[i], i, (on && (la_trig_edge == i)) ? la_tg_edge_fill[i] : 0x00303030,
                   on ? WHITE_COLOR : 0x00606060);     //v1.01l2

  //Pattern: X (does not count), 0, 1 per channel, two rows of 8
  on = (la_trig_mode == LA_TRIG_PATTERN);

  for(i = 0; i < nch; i++)
  {
    bit = 1 << i;
    q = la_catu(la_cat(t, "D"), i);
    la_cat(q, (la_trig_mask & bit) ? ((la_trig_value & bit) ? "  1" : "  0") : "  X");
#if 0 //v1.01l2: in the colour of the channel: X a frame, 0 / 1 filled (Dusan)
    la_button(LA_TW_X + ((i % 8) * 82), LA_TW_PAT_Y + ((i / 8) * 46), 76, 40, t,
              (on && (la_trig_mask & bit)) ? 0x00704000 : 0x00303030, on ? WHITE_COLOR : 0x00606060);
#endif
#if 0 //v1.01l4: grey and inactive when the mode is not Pattern (Dusan)
    la_chan_btn(LA_TW_X + ((i % 8) * 82), LA_TW_PAT_Y + ((i / 8) * 46), 76, 40, t, "", i, on && (la_trig_mask & bit));     //v1.01l2
#endif
    if(on)
      la_chan_btn(LA_TW_X + ((i % 8) * 82), LA_TW_PAT_Y + ((i / 8) * 46), 76, 40, t, "", i, (la_trig_mask & bit) != 0);     //v1.01l4
    else
      la_button(LA_TW_X + ((i % 8) * 82), LA_TW_PAT_Y + ((i / 8) * 46), 76, 40, t, 0x00202020, 0x00606060);     //v1.01l4
  }

  //Pre-trigger and wait
  on = (la_trig_mode != LA_TRIG_OFF);

  for(i = 0; i < LA_TRIG_PRES; i++)
  {
    la_cat(la_catu(t, la_trig_pres[i]), " %");
#if 0 //v1.01l2: 8 steps, narrower
    la_button(LA_TW_X + (i * 90), LA_TW_PRE_Y, 84, 40, t, (la_trig_pre_i == i) ? LA_TG_PRE_F : 0x00303030, on ? WHITE_COLOR : 0x00606060);     //v1.01j5
#endif
    la_button(LA_TW_X + (i * LA_TW_PP), LA_TW_PRE_Y, LA_TW_PW, 40, t, (la_trig_pre_i == i) ? LA_TG_PRE_F : 0x00303030, on ? WHITE_COLOR : 0x00606060);     //v1.01l2
  }

#if 0 //v1.01k5: + no limit and Repeat; trigger off: Delay 0 .. 30 s
  for(i = 0; i < LA_TRIG_WAITS; i++)
  {
    la_cat(la_catu(t, la_trig_waits[i]), " s");
    la_button(LA_TW_X + (i * 90), LA_TW_WAIT_Y, 84, 40, t, (la_trig_wait_i == i) ? LA_TG_WAIT_F : 0x00303030, on ? WHITE_COLOR : 0x00606060);     //v1.01j5
  }
#endif
  if(on)
  {
    for(i = 0; i < LA_TRIG_WAITS; i++)
    {
      if(la_trig_waits[i])
        la_cat(la_catu(t, la_trig_waits[i]), " s");
      else
        la_cat(t, "no limit");

#if 0 //v1.01l2: as wide as the Pre-trigger buttons, Repeat at the right
      la_button(LA_TW_X + (i * 90), LA_TW_WAIT_Y, 84, 40, t, (la_trig_wait_i == i) ? LA_TG_WAIT_F : 0x00303030, WHITE_COLOR);
    }

    la_button(LA_TW_X + 470, LA_TW_WAIT_Y, 150, 40, "Repeat", la_repeat ? 0x00006000 : 0x00303030, WHITE_COLOR);
#endif
      la_button(LA_TW_X + (i * LA_TW_PP), LA_TW_WAIT_Y, LA_TW_PW, 40, t, (la_trig_wait_i == i) ? LA_TG_WAIT_F : 0x00303030, WHITE_COLOR);     //v1.01l2
    }

    la_button(LA_TW_X + LA_TW_REP_X, LA_TW_WAIT_Y, LA_TW_REP_W, 40, "Repeat", la_repeat ? 0x00006000 : 0x00303030, WHITE_COLOR);     //v1.01l2
  }
  else
  {
    for(i = 0; i < LA_DELAYS; i++)
    {
      la_cat(la_catu(t, la_delays[i]), " s");
#if 0 //v1.01l2: as the Pre-trigger buttons
      la_button(LA_TW_X + (i * 82), LA_TW_WAIT_Y, 76, 40, t, (la_delay_i == i) ? LA_TG_WAIT_F : 0x00303030, WHITE_COLOR);
#endif
      la_button(LA_TW_X + (i * LA_TW_PP), LA_TW_WAIT_Y, LA_TW_PW, 40, t, (la_delay_i == i) ? LA_TG_WAIT_F : 0x00303030, WHITE_COLOR);     //v1.01l2
    }
  }

  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
#if 0 //v1.01j4: two lines
  display_text(20, 404, (int8 *)"Pattern: tap a channel for X -> 1 -> 0. The capture waits for the trigger at most the wait time.");
#endif
#if 0 //v1.01j5: 4 px more between the lines
  display_text(20, 396, (int8 *)"Pattern: tap a channel for X -> 1 -> 0.");
  display_text(20, 412, (int8 *)"The capture waits for the trigger at most the wait time.");
#endif
#if 0 //v1.01j6: a menu
  display_text(20, 394, (int8 *)"Pattern: tap a channel for X -> 1 -> 0.");
#endif
#if 0 //v1.01l3: next to Close (Dusan), Pattern window
  display_text(20, 394, (int8 *)"Pattern: tap a channel, then 0, 1 or X.");
#endif
#if 0 //v1.01k5: no limit, Repeat, Delay
  display_text(20, 414, (int8 *)"The capture waits for the trigger at most the wait time.");
#endif
#if 0 //v1.01l3: next to Close in 3 lines
  display_text(20, 414, (int8 *)((la_trig_mode == LA_TRIG_OFF) ? "Trigger off: Capture starts after the delay (a countdown, a tap stops it)." :
                                                                  "Waits at most the wait time (no limit: until a tap). Repeat: the next trigger after each record."));
#endif
  //v1.01l3: three lines left of Close (at most 81 characters of font_0)
  display_text(20, 424, (int8 *)"Pattern: tap a channel, then Low, Any or High of D0..D7 (D8..D15).");

  if(la_trig_mode == LA_TRIG_OFF)
    display_text(20, 440, (int8 *)"Trigger off: Capture starts after the delay (a countdown, a tap stops it).");
  else
  {
    display_text(20, 440, (int8 *)"Waits at most the wait time (no limit: until a tap).");
    display_text(20, 456, (int8 *)"Repeat: the next trigger after each record. Center T: trigger in the middle.");
  }

  la_button(680, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);

  //v1.01j5: the Trigger button at the top shows the change at once
  la_draw_buttons(0xFF);
#if 0 //v1.01j5: with the buttons at the top
  la_show(0, LA_INFO_Y, 800, 480 - LA_INFO_Y);
#endif
  la_show(0, 0, 800, 480);
}

#if 0 //v1.01j4: returns a button at the top that was tapped
LA_NOINLINE static void la_trigger_window(void)
#endif
LA_NOINLINE static uint32 la_trigger_window(void)
{
  uint32 next = 0xFF;
#if 0 //v1.01l3: bit only in the old Pattern menu
  uint32 x, y, i, bit, nch;
#endif
  uint32 x, y, i, nch;     //v1.01l3
  int32  r;

  la_trigger_draw();
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    tp_i2c_wait_for_touch_release();

    //v1.01j4: a button at the top closes the window and runs next
    if(y < LA_INFO_Y)
    {
      next = la_button_at(x, y);

      if(next != 0xFF)
        break;

      continue;
    }

    if((x >= 680) && (y >= 426))
      break;

    if(x < LA_TW_X)
      continue;

    i = (x - LA_TW_X);

    if((y >= LA_TW_MODE_Y) && (y < (LA_TW_MODE_Y + 40)))
    {
      if((i >= LA_TW_CTT_X) && (i < (LA_TW_CTT_X + LA_TW_CTT_W)))
        la_cap_to_trig ^= 1;     //v1.01l2
      else if((i / 110) < 3)
        la_trig_mode = i / 110;
    }
    else if((y >= LA_TW_EDGE_Y) && (y < (LA_TW_EDGE_Y + 40)))
    {
      if(i < 160)
      {
        nch = la_dev_channels();
        la_pick_nch = nch;
        la_pick_chan = 1;     //v1.01l2: the channels in their colours
        la_pick_cc   = 1;     //v1.01l5: Cancel left, Close right, the buttons lower
        la_pick_dy   = 16;
        r = la_pick2("Trigger channel", nch, 8, la_trig_ch, 0, la_trig_chan_text);
        la_pick_chan = 0;
        la_pick_cc   = 0;
        la_pick_dy   = 0;

        if((r >= 0) && (r < LA_PICK_BTN))
          la_trig_ch = r;
      }
      else if((i >= 180) && (((i - 180) / 110) < 3))
        la_trig_edge = (i - 180) / 110;

      la_trig_mode = LA_TRIG_EDGE;
    }
    else if((y >= LA_TW_PAT_Y) && (y < (LA_TW_PAT_Y + 92)))
    {
      i = ((i / 82) < 8) ? ((i / 82) + (((y - LA_TW_PAT_Y) / 46) * 8)) : 99;

      //v1.01l3: the Pattern window of the 8 channels of the tapped row (Dusan)
      //v1.01l4: only in the mode Pattern (else the row is grey and inactive)
      if((i < la_dev_channels()) && (la_trig_mode == LA_TRIG_PATTERN))
      {
        next = la_pattern_window(i / 8);

        if(next != 0xFF)
          break;
      }
#if 0 //v1.01l3: the Pattern window above
      if(i < la_dev_channels())
      {
#if 0 //v1.01j6: a menu 0 / 1 / X (Dusan)
        //X -> 1 -> 0 -> X
        bit = 1 << i;

        if(!(la_trig_mask & bit))
        {
          la_trig_mask  |= bit;
          la_trig_value |= bit;
        }
        else if(la_trig_value & bit)
          la_trig_value &= ~bit;
        else
          la_trig_mask &= ~bit;
#endif
        char ttl[32];
        int32 c;

        bit = 1 << i;
        la_catu(la_cat(ttl, "Pattern: level of D"), i);
        c = la_pick2(ttl, 3, 3, !(la_trig_mask & bit) ? 2 : (la_trig_value & bit) ? 1 : 0, 0, la_pat_text);

        if(c == 0)
        {
          la_trig_mask  |= bit;
          la_trig_value &= ~bit;
        }
        else if(c == 1)
        {
          la_trig_mask  |= bit;
          la_trig_value |= bit;
        }
        else if(c == 2)
          la_trig_mask &= ~bit;

        la_trig_mode = LA_TRIG_PATTERN;
      }
#endif
    }
    else if((y >= LA_TW_PRE_Y) && (y < (LA_TW_PRE_Y + 40)))
    {
#if 0 //v1.01l2: 8 narrower buttons
      if((i / 90) < LA_TRIG_PRES)
        la_trig_pre_i = i / 90;
#endif
      if((i / LA_TW_PP) < LA_TRIG_PRES)
        la_trig_pre_i = i / LA_TW_PP;     //v1.01l2
    }
    else if((y >= LA_TW_WAIT_Y) && (y < (LA_TW_WAIT_Y + 40)))
    {
#if 0 //v1.01k5: Delay when the trigger is off, Repeat
      if((i / 90) < LA_TRIG_WAITS)
        la_trig_wait_i = i / 90;
#endif
#if 0 //v1.01l2: narrower buttons, Repeat at the right
      if(la_trig_mode == LA_TRIG_OFF)
      {
        if((i / 82) < LA_DELAYS)
          la_delay_i = i / 82;
      }
      else if((i / 90) < LA_TRIG_WAITS)
        la_trig_wait_i = i / 90;
      else if((i >= 470) && (i < 620))
        la_repeat ^= 1;
#endif
      if(la_trig_mode == LA_TRIG_OFF)
      {
        if((i / LA_TW_PP) < LA_DELAYS)
          la_delay_i = i / LA_TW_PP;
      }
      else if((i / LA_TW_PP) < LA_TRIG_WAITS)
        la_trig_wait_i = i / LA_TW_PP;
      else if((i >= LA_TW_REP_X) && (i < (LA_TW_REP_X + LA_TW_REP_W)))
        la_repeat ^= 1;
    }

    la_trigger_draw();
  }

  la_settings_save();

  return(next);     //v1.01j4
}

//----------------------------------------------------------------------------------------------------------------------------------
//Actions

static void la_result_from_run(LA_RUN *r)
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

#if 0 //v1.01k5: Delay, Stop, Repeat (new below)
LA_NOINLINE static void la_do_capture(void)
{
  LA_RUN r;
  uint32 bytes = la_size_bytes(la_size_i);

  if(!la_dev || !la_fw_ok)
  {
    la_set_result("No analyzer with firmware connected", RED_COLOR);
    return;
  }

  if(bytes > la_buf_size)
    bytes = la_buf_size;

#if 0 //v1.01j2: with the trigger
  la_busy("Capturing ...");

  if(!la_capture(la_rates[la_rate_i], la_wide, bytes, &r))
  {
    if(!la_fw_wait)
      la_set_result("Capture not started (see the log)", RED_COLOR);

    return;
  }

  la_d0_stats();
  la_post_capture();
  la_result_from_run(&r);

  //Show the start of the record, about 2 us per pixel
  la_first = 0;
  la_zoom  = 0;

  while((la_zoom < 15) && ((la_rates[la_rate_i] >> la_zoom) > 500000))
    la_zoom++;

  la_view = LA_VIEW_TRACES;
#endif
  if(la_trig_mode == LA_TRIG_OFF)
    la_busy("Capturing ...");
  else
  {
    char t[60], *p;

    p = la_cat(t, "Waiting for the trigger (at most ");
    p = la_catu(p, la_trig_waits[la_trig_wait_i]);
    la_cat(p, " s) ...");
    la_busy(t);
  }

  if(!la_capture_trig(la_rates[la_rate_i], la_wide, bytes, &r))
  {
    if(!la_fw_wait && (la_result_color != RED_COLOR))
      la_set_result("Capture not started (see the log)", RED_COLOR);

    return;
  }

  la_d0_stats();
  la_post_capture();
  la_decode();     //v1.01j3
  la_cur_a = LA_NO_TRIG;
  la_cur_b = LA_NO_TRIG;

  //About 2 us per pixel
  la_first = 0;
  la_zoom  = 0;

  while((la_zoom < 15) && ((la_rates[la_rate_i] >> la_zoom) > 500000))
    la_zoom++;

  if(la_trig_mode == LA_TRIG_OFF)
    la_result_from_run(&r);
  else
  {
    char t[100], *p;

    if(la_trig_pos != LA_NO_TRIG)
    {
      p = la_cat(t, "Trigger at sample ");
      p = la_catu(p, la_trig_pos);
      p = la_cat(p, " of ");
      p = la_catu(p, la_samples());
      p = la_cat(p, " (pre ");
      p = la_catu(p, la_trig_pres[la_trig_pre_i]);
      la_cat(p, " %)");
      la_set_result(t, GREEN_COLOR);

      //The trigger where the pre-trigger part puts it on the screen
      {
        uint32 back = (uint32)(((uint64)la_shown() * la_trig_pres[la_trig_pre_i]) / 100);

        la_first = (la_trig_pos > back) ? (la_trig_pos - back) : 0;
      }
    }
    else
    {
      p = la_cat(t, "NO TRIGGER within ");
      p = la_catu(p, la_trig_waits[la_trig_wait_i]);
      p = la_cat(p, " s: the last ");
      p = la_catu(p, la_samples());
      la_cat(p, " samples");
      la_set_result(t, ORANGE_COLOR);
    }
  }

  la_limit_first();
  la_view = LA_VIEW_TRACES;
}
#endif
//v1.01k5: Capture: a Delay with a countdown (trigger off), Stop by a touch (the button shows Stop), Repeat (trigger on):
//after each record the next trigger, until Stop. Repeat uses the two halves of the buffer when the record fits twice: the
//last record stays on the screen while waiting for the next one.
LA_NOINLINE static void la_top_buttons(void)
{
  display_set_screen_buffer(displaybuffertmp);
  la_draw_buttons(0xFF);
  la_show(0, 0, 800, 42);
}

//v1.01k7: the progress in the Stop button (from logic_analyzer.c every 200 ms). fast: only the bar grows, straight on the
//screen (a few us, nothing of the FX2 data is lost); else the whole button with the time.
static uint32 la_prog_w = 0;

void la_progress(uint32 ms, uint32 total_ms, uint32 mode, uint32 fast)
{
  uint32 x = la_btn_x[LA_B_CAPTURE], y = LA_BTN_Y, w = la_btn_w[LA_B_CAPTURE], h = LA_BTN_H, bw = 0;
  char   t[24], *p;

  if(!la_capturing)
    return;

  if(total_ms && (mode != 3))
    bw = ((w - 8) * ((ms > total_ms) ? total_ms : ms)) / total_ms;

  if(fast)
  {
    if(bw > la_prog_w)
    {
      display_set_screen_buffer((uint16 *)maindisplaybuffer);
      display_set_fg_color(WHITE_COLOR);
      display_fill_rect(x + 4 + la_prog_w, y + h - 4, bw - la_prog_w, 1);     //v1.01k8: at the bottom edge
      display_set_screen_buffer(displaybuffertmp);
      la_prog_w = bw;
    }

    return;
  }

  display_set_screen_buffer(displaybuffertmp);
  la_button(x, y, w, h, "", (mode == 3) ? 0x00806000 : 0x00A00000, WHITE_COLOR);
  display_set_font(&font_2);
  display_set_fg_color(WHITE_COLOR);
  //v1.01k9: Stopping in the middle (no time, no bar then), font_3
  if(mode == 3)
  {
    la_button(x, y, w, h, "Stopping", 0x00806000, WHITE_COLOR);
    la_show(x, y, w + 1, h + 1);
    return;
  }

  {
    const char *s = (mode == 3) ? "Stopping" : "Stop";

    display_text(x + ((w - la_text_w(s)) / 2), y + 1, (int8 *)s);     //v1.01k8: at the top (was y + 3)
  }

  p = t;
  *p = 0;

  if(mode == 1)
    p = la_cat(p, "W ");
  else if(mode == 2)
    p = la_cat(p, "T+");

  if(mode != 3)
  {
    p = la_catu(p, ms / 1000);
    p = la_cat(p, ".");
    p = la_catu(p, (ms / 100) % 10);

    if(total_ms && (mode != 2))
    {
      p = la_cat(p, "/");
      p = la_catu(p, total_ms / 1000);
      p = la_cat(p, ".");
      p = la_catu(p, (total_ms / 100) % 10);
    }

    la_cat(p, " s");
  }

  display_set_fg_color(0x00FFD0D0);
  display_text(x + ((w > la_text_w(t)) ? ((w - la_text_w(t)) / 2) : 0), y + 14, (int8 *)t);     //v1.01k8: was y + 17

  //v1.01k8: the bar at the bottom edge (it covered the time)
  if(bw)
  {
    display_set_fg_color(WHITE_COLOR);
    display_fill_rect(x + 4, y + h - 4, bw, 1);
  }

  la_prog_w = bw;
  la_show(x, y, w + 1, h + 1);
}

//The countdown of the Delay; 0 = stopped by a touch
LA_NOINLINE static uint32 la_delay_wait(void)
{
  uint32 t0 = timer0_get_ticks(), ms = la_delays[la_delay_i] * 1000, el, left, last = 0xFFFFFFFF;
  char   t[60], *p;

  havetouch = 0;

  while(1)
  {
    el = timer0_get_ticks() - t0;

    if(el >= ms)
      return(1);

    left = (ms - el + 99) / 100;     //0.1 s

    if(left != last)
    {
      last = left;
      p = la_cat(t, "Capture in ");
      p = la_catu(p, left / 10);
      p = la_cat(p, ".");
      p = la_catu(p, left % 10);
      la_cat(p, " s");
      la_busy(t);

      //Big in the middle of the area
      display_set_screen_buffer(displaybuffertmp);
      display_set_fg_color(0x00202020);
      display_fill_rounded_rect(270, LA_AREA_Y + 130, 260, 80, 8);
      display_set_fg_color(YELLOW_COLOR);
      display_draw_rounded_rect(270, LA_AREA_Y + 130, 260, 80, 8);
      display_set_font(&font_3);
      display_text(400 - (la_text_w(t) / 2), LA_AREA_Y + 145, (int8 *)t);
      display_set_font(&font_2);
      display_set_fg_color(0x00A0A0A0);
      display_text(400 - (la_text_w("tap = Stop") / 2), LA_AREA_Y + 180, (int8 *)"tap = Stop");
      la_show(270, LA_AREA_Y + 130, 262, 82);
    }

    tp_i2c_read_status();

    if(havetouch)
    {
      tp_i2c_wait_for_touch_release();
      return(0);
    }
  }
}

//v1.01l2: the view before a capture: zoom and position stay after it (Dusan: a new Capture / Repeat zoomed out, the
//same bit / byte after the trigger must stay on the screen). Reset only when the rate or the record length changed.
static uint32 la_keep_ok      = 0;
static uint32 la_keep_rate    = 0;
static uint32 la_keep_samples = 0;
static uint32 la_keep_trig    = LA_NO_TRIG;
static uint32 la_keep_first   = 0;

static void la_keep_view(void)
{
  la_keep_ok      = (la_samples() != 0);
  la_keep_rate    = la_got_rate;
  la_keep_samples = la_samples();
  la_keep_trig    = la_trig_pos;
  la_keep_first   = la_first;
}

//v1.01l2: the trigger in the middle of the screen, the zoom stays (Capture to trigger, T button)
static void la_view_to_trig(void)
{
  if(la_trig_pos == LA_NO_TRIG)
    return;

  la_first = (la_trig_pos > (la_shown() / 2)) ? (la_trig_pos - (la_shown() / 2)) : 0;
  la_limit_first();
}

//After a record: summaries, decoding, zoom (first: the start / the trigger), the result line
//v1.01l6: times of the processing steps of the last record (ms) for the times line of the log
static uint32 la_t_post = 0, la_t_dec = 0, la_t_save = 0;

//v1.01l6: one line after each record: ring turn, D0 + summaries, decoding, auto save
static void la_times_log(void)
{
  glog_begin();
  glog_s("Processing times: rotate ");
  glog_dec(la_t_rotate);
  glog_s(" ms, D0 + summaries ");
  glog_dec(la_t_post);
  glog_s(" ms, decode ");
  glog_dec(la_t_dec);
  glog_s(" ms, auto save ");
  glog_dec(la_t_save);
  glog_s(" ms (");
  glog_dec(la_samples());
  glog_s(" samples)");
  glog_end();
}

LA_NOINLINE static void la_capture_show(LA_RUN *r, uint32 first, uint32 rep)
{
  char t[100], *p;
  uint32 kept;     //v1.01l2
  uint32 t0;       //v1.01l6

#if 0 //v1.01l6: the times of the steps
  la_d0_stats();
  la_post_capture();
  la_decode();     //v1.01j3
#endif
  t0 = timer0_get_ticks();
  la_d0_stats();          //v1.01l6: only the request, la_post_capture makes the D0 line in its pass
  la_post_capture();
  la_t_post = timer0_get_ticks() - t0;
  t0 = timer0_get_ticks();
  la_decode();
  la_t_dec = timer0_get_ticks() - t0;

  //v1.01l2: the view of the last record stays when the rate and the length are the same
  kept = la_keep_ok && (la_keep_rate == la_got_rate) && (la_keep_samples == la_samples());

#if 0 //v1.01l2: only when the view cannot stay
  if(first)
#endif
  if(first && !kept)
  {
    la_cur_a = LA_NO_TRIG;
    la_cur_b = LA_NO_TRIG;

    //About 2 us per pixel
    la_first = 0;
    la_zoom  = 0;

    while((la_zoom < 15) && ((la_rates[la_rate_i] >> la_zoom) > 500000))
      la_zoom++;
  }

  if(la_trig_mode == LA_TRIG_OFF)
  {
    if(la_stop_req && (r->c.reason == UH_CAP_STOPPED))
    {
      p = la_cat(t, "STOPPED: ");
      p = la_catu(p, la_samples());
      la_cat(p, " samples");
      la_set_result(t, ORANGE_COLOR);
    }
    else
      la_result_from_run(r);
  }
  else if(la_trig_pos != LA_NO_TRIG)
  {
    p = t;

    if(rep)
    {
#if 0 //v1.01l3: shorter (the analyzer stays at the right of the line)
      p = la_cat(p, "Repeat, trigger ");
#endif
      p = la_cat(p, "Repeat ");     //v1.01l3
      p = la_catu(p, la_trig_count);
      p = la_cat(p, ": ");
    }

#if 0 //v1.01l3: shorter
    p = la_cat(p, "Trigger at sample ");
#endif
    p = la_cat(p, "Trigger at ");     //v1.01l3
    p = la_catu(p, la_trig_pos);
    p = la_cat(p, " of ");
    p = la_catu(p, la_samples());
    p = la_cat(p, " (pre ");
    p = la_catu(p, la_trig_pres[la_trig_pre_i]);
    p = la_cat(p, " %)");

    if(la_stop_req)
      p = la_cat(p, ", stopped");

    la_set_result(t, GREEN_COLOR);

#if 0 //v1.01l2: Capture to trigger, else the same place after the trigger as before
    //The trigger where the pre-trigger part puts it on the screen (Repeat: only the first time, the zoom stays)
    if(first || (la_trig_pos < la_first) || (la_trig_pos >= (la_first + la_shown())))
    {
      uint32 back = (uint32)(((uint64)la_shown() * la_trig_pres[la_trig_pre_i]) / 100);

      la_first = (la_trig_pos > back) ? (la_trig_pos - back) : 0;
    }
#endif
    if(la_cap_to_trig)
      la_view_to_trig();     //v1.01l2: the trigger in the middle, the zoom stays
    else if(kept && (la_keep_trig != LA_NO_TRIG))
    {
      //v1.01l2: the same distance from the trigger as before (with Repeat the same bit / byte stays on the screen)
      int32 f = (int32)la_trig_pos - ((int32)la_keep_trig - (int32)la_keep_first);

      la_first = (f > 0) ? (uint32)f : 0;
    }
    else if(!kept || (la_trig_pos < la_first) || (la_trig_pos >= (la_first + la_shown())))
    {
      //The trigger where the pre-trigger part puts it on the screen (the first record or a new rate / length)
      uint32 back = (uint32)(((uint64)la_shown() * la_trig_pres[la_trig_pre_i]) / 100);

      la_first = (la_trig_pos > back) ? (la_trig_pos - back) : 0;
    }
  }
  else
  {
    if(la_stop_req)
      p = la_cat(t, "STOPPED without trigger: the last ");
    else
    {
      p = la_cat(t, "NO TRIGGER within ");
      p = la_catu(p, la_trig_waits[la_trig_wait_i]);
      p = la_cat(p, " s: the last ");
    }

    p = la_catu(p, la_samples());
    la_cat(p, " samples");
    la_set_result(t, ORANGE_COLOR);
  }

  la_limit_first();
  la_view = LA_VIEW_TRACES;
  la_keep_view();     //v1.01l2: the next record of Repeat keeps this view
}

LA_NOINLINE static void la_do_capture(void)
{
  LA_RUN r;
  uint32 bytes = la_size_bytes(la_size_i);
  uint32 rep   = la_repeat && (la_trig_mode != LA_TRIG_OFF);
  uint32 half  = 0, k = 0, have = 0, shown = 0;
  char   t[80], *p;

  if(!la_dev || !la_fw_ok)
  {
    la_set_result("No analyzer with firmware connected", RED_COLOR);
    return;
  }

  if(bytes > la_buf_size)
    bytes = la_buf_size;

  la_capturing = 1;
  la_prog_w    = 0;     //v1.01k7
  la_top_buttons();

  //Delay (trigger off)
  if((la_trig_mode == LA_TRIG_OFF) && la_delays[la_delay_i] && !la_delay_wait())
  {
    la_set_result("Capture stopped during the delay", ORANGE_COLOR);
    la_capturing = 0;
    return;
  }

  la_trig_count = 0;
  la_cap_dst    = 0;
  la_keep_view();     //v1.01l2: zoom and position of the record shown now

  if(rep && ((2 * (bytes + 4096)) <= la_buf_size))
    half = (la_buf_size / 2) & ~0xFFFF;

  while(1)
  {
    if(la_trig_mode == LA_TRIG_OFF)
      la_busy("Capturing ... (tap = Stop)");
    else
    {
      p = t;

      if(rep)
      {
        p = la_cat(p, "Repeat, ");
        p = la_catu(p, la_trig_count);
        p = la_cat(p, " triggers: ");
      }

      p = la_cat(p, "waiting for the trigger");

      if(la_trig_waits[la_trig_wait_i])
      {
        p = la_cat(p, " (at most ");
        p = la_catu(p, la_trig_waits[la_trig_wait_i]);
        p = la_cat(p, " s)");
      }

      la_cat(p, " ... tap = Stop");
      la_busy(t);
    }

    la_prog_w = 0;     //v1.01k7: the bar from 0 again (Repeat)

    if(half)
    {
      la_cap_dst      = la_buf_base + ((k & 1) ? half : 0);
      la_cap_dst_size = half;
    }

    la_t_rotate = 0;     //v1.01l6: no ring turn without a trigger
    la_t_save   = 0;

    if(!la_capture_trig(la_rates[la_rate_i], la_wide, bytes, &r))
    {
      if(!la_fw_wait && (la_result_color != RED_COLOR))
        la_set_result("Capture not started (see the log)", RED_COLOR);

      break;
    }

    if(la_tr_pos != LA_NO_TRIG)
      la_trig_count++;

    //Repeat: a wait that ended without trigger starts the next one (the last record stays)
    if(rep && (la_tr_pos == LA_NO_TRIG) && !la_stop_req)
      continue;

    //Two halves: the new record is the record when it has the trigger (or there is none yet)
    if(half)
    {
      if((la_tr_pos != LA_NO_TRIG) || !have)
      {
        la_buf       = la_cap_dst;
        la_got_bytes = la_tr_bytes;
        la_got_wide  = la_wide;
        la_got_rate  = la_rates[la_rate_i];
        la_trig_pos  = la_tr_pos;
        have = 1;
        k++;
      }
      else
        break;     //stopped while waiting: the last record stays as it is
    }

    la_busy(la_stop_req ? "Stopped: processing the record ..." : "Processing the record ...");     //v1.01k7
    la_capture_show(&r, !shown, rep);
    shown = 1;

    //v1.01l0: Auto save .sr (More)
    if(la_autosave && la_got_bytes)
    {
      char   res[100], name[24];
      uint32 col = la_result_color, k;

      for(k = 0; (k < 99) && la_result[k]; k++)
        res[k] = la_result[k];

      res[k] = 0;
      la_busy("Auto save .sr ...");
      name[0] = 0;
      la_t_save = timer0_get_ticks();     //v1.01l6

      if(la_sr_save(name))
      {
        if((la_len(res) + la_len(name)) < 88)
        {
          p = la_cat(res + la_len(res), ", saved ");
          la_cat(p, name);
        }

        la_set_result(res, col);
      }
      else if(la_result_color != RED_COLOR)
        la_set_result("Auto save failed (see the log)", RED_COLOR);

      la_t_save = timer0_get_ticks() - la_t_save;     //v1.01l6
    }

    la_times_log();     //v1.01l6: the times of the processing steps

    if(!rep || la_stop_req)
      break;

    //Show it and go on (a touch now stops too)
    la_draw_all();
    tp_i2c_read_status();

    if(havetouch)
    {
      la_stop_req = 1;
      break;
    }
  }

  //Repeat in the second half: the record back to the start of the buffer (the rest of the page uses la_buf_base)
  if(la_buf != la_buf_base)
  {
    uint32 *d = (uint32 *)la_buf_base, *s = (uint32 *)la_buf, n = (la_got_bytes + 3) / 4;

    while(n--)
      *d++ = *s++;

    la_buf = la_buf_base;
  }

  if(rep && la_stop_req && have && (la_result_color != RED_COLOR))
  {
    p = la_cat(t, "Repeat stopped after ");
    p = la_catu(p, la_trig_count);
    la_cat(p, " triggers");
    la_set_result(t, (la_trig_pos != LA_NO_TRIG) ? GREEN_COLOR : ORANGE_COLOR);
  }

  la_cap_dst   = 0;
  la_capturing = 0;

  if(la_stop_req)
    tp_i2c_wait_for_touch_release();
}

//Speed test: rising sample rates, each for about 0.4 s
LA_NOINLINE static void la_do_speed_test(void)
{
  static const uint8 rates8[]  = { 10, 13, 15, 16, 18, 19, 21, 22, 23 };   //1, 2, 3, 4, 6, 8, 12, 16, 24 MS/s
  static const uint8 rates16[] = { 10, 13, 15, 16, 18, 19, 21 };           //1, 2, 3, 4, 6, 8, 12 MS/s
  const uint8 *list = la_wide ? rates16 : rates8;
  uint32 n = la_wide ? sizeof(rates16) : sizeof(rates8);
  uint32 i, rate, bytes, best = 0, best_bpms = 0, first_bad = 0, any = 0;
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
    p = la_cat_rate(p, rate);
    p = la_cat(p, " ... (touch = stop)");
    la_busy(t);

    if(!la_capture(rate, la_wide, bytes, &r))
      break;

    //v1.01k7: the new log line at once
    if(la_view == LA_VIEW_LOG)
    {
      la_log_seq = glog_get_seq();
      display_set_screen_buffer(displaybuffertmp);
      la_draw_log();
      la_show(0, LA_AREA_Y, 800, LA_LOGW_H + 1);
    }

    any = 1;

    if(r.ok)
    {
      best = rate;
      best_bpms = r.got_bpms;
    }
    else if(!first_bad)
    {
      first_bad = rate;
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

  if(any)
  {
    la_d0_stats();
    la_post_capture();
    la_decode();     //v1.01j3
  }

#if 0 //v1.01k7: + channels
  p = la_cat(t, "Speed test: ");
#endif
  p = la_cat(t, "Speed test ");
  p = la_catu(p, la_wide ? 16 : 8);
  p = la_cat(p, " ch: ");

  if(best)
  {
    p = la_cat(p, "OK up to ");
    p = la_cat_rate(p, best);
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
    p = la_cat_rate(p, first_bad);
  }

  glog_line(t);

  if(!la_fw_wait)
    la_set_result(t, first_bad ? ORANGE_COLOR : GREEN_COLOR);

  la_first = 0;
  la_zoom  = 6;
  la_view  = LA_VIEW_LOG;     //the log shows every step
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01j5: the table as a full screen window in the style of the scope's List (decoder.c i2ct_*: rows of 20 px from
//y 52, a title frame, the buttons on the right x 724 with a coloured name and a white value, Close red at the top). Own
//code (decoder.c stays as it is).

#define LT_ROWS         20
#define LT_ROW_H        20
#define LT_Y0           52
#define LT_W            700
#define LT_PB_X         724
#define LT_PB_W         70
#define LT_PB_H         44
#define LT_PB_FILL      0x00242C34
#define LT_Y_FMT        103
#define LT_Y_FILT       152
#define LT_Y_TOP        201
#define LT_Y_END        250
#define LT_Y_LOG        330
#define LT_Y_TRACES     381
#define LT_X_NUM        8
#define LT_X_TIME       56
#define LT_X_EVENT      190
#define LT_X_VALUE      290
#define LT_X_INFO       450

//v1.01j6: the panel as the scope's List (decoder.c I2CT_Y_*): Addr 54, Data 103, Chip 152, Next 201, Filter 250, Save 381,
//Load 430
#define LT6_Y_ADDR      54
#define LT6_Y_DATA      103
#define LT6_Y_CHIP      152
#define LT6_Y_NEXT      201
#define LT6_Y_FILT      250
#define LT6_Y_SAVE      381
#define LT6_Y_LOAD      430
#define LT6_EDIT_X      440             //Edit name / Delete name in the title band
#define LT6_DEL_X       580
#define LT6_BTN_W       130

#define LA_NAME_LEN     17              //register names (LA_REG_NAME - 1 of logic_analyzer_decoders.c)

static int32  la_lt_mark   = -1;        //marked row (index into la_lt_idx), -1 none
static uint32 la_lt_chipon = 1;         //Chip: Auto (names of \chips\i2c) / Off
static char   la_lt_status[64];

static uint32 la_lt_idx[LA_EV_MAX];     //(tentative, defined below with the filter)
static uint32 la_lt_n;

//v1.01j8: the Chip list of the List: Auto, Off, the chips (SHORT names)
static void la_chipsel_text(uint32 i, char *t1, char *t2)
{
  if(i == 0)
  {
    la_cat(t1, "Auto");
    la_cat(t2, "by the address");
  }
  else if(i == 1)
    la_cat(t1, "Off");
  else
    la_cat(t1, la_chip_short_of(i - 2));
}

//v1.01j7: the name of an event from the files of the scope: LIN / CAN ID, IR key, 1-Wire command (after the ROM
//command), SPI command (the first word after CS); 0 none
static const char *la_ev_name(uint32 i)
{
  const LA_EV *ev = &la_ev[i];

  switch(la_proto)
  {
    case LA_PROTO_LIN:
      return((ev->type == LA_EVT_PID) ? la_name_of(ev->v2, 0) : 0);

    case LA_PROTO_CAN:
      return((ev->type == LA_EVT_CANID) ? la_name_of(ev->v | ((ev->v2 & 0xFFF) << 16), 0) : 0);

    case LA_PROTO_IR:
      return((ev->type == LA_EVT_IR) ? la_name_of(ev->v2, ev->v) : 0);

    case LA_PROTO_1WIRE:
      //A function command: the byte after Skip ROM (CC) or after Match ROM (55) and its 8 ROM bytes
      if(ev->type != LA_EVT_DATA)
        return(0);

      if(i && (la_ev[i - 1].type == LA_EVT_DATA) && (la_ev[i - 1].v == 0xCC))
        return(la_name_of(ev->v, 0));

      if((i >= 9) && (la_ev[i - 9].type == LA_EVT_DATA) && (la_ev[i - 9].v == 0x55))
        return(la_name_of(ev->v, 0));

      return(0);

    case LA_PROTO_SPI:
      if((ev->type == LA_EVT_SPI) && (!i || (la_ev[i - 1].type == LA_EVT_CS_ON)))
        return(la_name_of(ev->v, 0));

      return(0);
  }

  return(0);
}

//v1.01j7: a row that can get a name as in the scope's List: LIN / CAN ID, IR key (I2C register: la_lt_regrow)
static uint32 la_lt_coderow(int32 r, uint32 *code, uint32 *addr)
{
  const LA_EV *ev;

  if((r < 0) || ((uint32)r >= la_lt_n))
    return(0);

  ev = &la_ev[la_lt_idx[r]];
  *addr = 0;

  if((la_proto == LA_PROTO_LIN) && (ev->type == LA_EVT_PID))
    *code = ev->v2;
  else if((la_proto == LA_PROTO_CAN) && (ev->type == LA_EVT_CANID))
    *code = ev->v | ((ev->v2 & 0xFFF) << 16);
  else if((la_proto == LA_PROTO_IR) && (ev->type == LA_EVT_IR))
  {
    *code = ev->v2;
    *addr = ev->v;
  }
  else
    return(0);

  return(1);
}

//The marked row is an I2C register byte (the first data after a write address): it can get a name
static uint32 la_lt_regrow(int32 r, uint32 *dev, uint32 *reg)
{
  uint32 i;

  if((r < 0) || ((uint32)r >= la_lt_n) || (la_proto != LA_PROTO_I2C))
    return(0);

  i = la_lt_idx[r];

  if(!i || (la_ev[i].type != LA_EVT_DATA) || (la_ev[i - 1].type != LA_EVT_ADDR) || (la_ev[i - 1].v & 1))
    return(0);

  *dev = la_ev[i - 1].v >> 1;
  *reg = la_ev[i].v;
  return(1);
}

static uint32 la_lt_idx[LA_EV_MAX];     //the events after the filter
static uint32 la_lt_n      = 0;
static uint32 la_lt_filter = 0;         //0 all, 1 values (no S / P / CS), 2 errors and NACK

static void la_lt_filter_apply(void)
{
  uint32 i, t;

  la_lt_n = 0;

  for(i = 0; i < la_nev; i++)
  {
    t = la_ev[i].type;

    if((la_lt_filter == 1) && ((t == LA_EVT_START) || (t == LA_EVT_RESTART) || (t == LA_EVT_STOP) || (t == LA_EVT_CS_ON) || (t == LA_EVT_CS_OFF)))
      continue;

    if((la_lt_filter == 2) && !la_ev[i].flags)
      continue;

    la_lt_idx[la_lt_n++] = i;
  }
}

static void la_lt_pbutton(uint32 y, const char *l1, const char *l2, uint32 color, uint32 active)
{
  display_set_fg_color(active ? ORANGE_COLOR : LT_PB_FILL);
  display_fill_rounded_rect(LT_PB_X, y, LT_PB_W, LT_PB_H, 3);
  display_set_fg_color(active ? ORANGE_COLOR : color);
  display_draw_rounded_rect(LT_PB_X, y, LT_PB_W, LT_PB_H, 3);
  display_set_font(&font_3);
  display_set_fg_color(active ? BLACK_COLOR : color);
  display_text(LT_PB_X + (LT_PB_W / 2) - (la_text_w(l1) / 2), y + 4, (int8 *)l1);
  display_set_fg_color(active ? BLACK_COLOR : WHITE_COLOR);
  display_text(LT_PB_X + (LT_PB_W / 2) - (la_text_w(l2) / 2), y + 23, (int8 *)l2);
}

#if 0 //v1.01j8: the look and the colours of the scope's List (decoder.c i2ct_draw, i2ct_frame, i2ct_frame_end) copied
LA_NOINLINE static void la_lt_draw(uint32 top)
{
  static const char *const fmts[4]  = { "HEX", "0xHEX", "DEC", "BIN" };
  static const char *const filts[3] = { "All", "Values", "Errors" };
  static const char *const names[]  = { "", "START", "RESTART", "STOP", "ADDRESS", "DATA", "UART", "SPI", "CS on", "CS off", "ERROR",
                                        "RESET", "PRESENCE", "BREAK", "SYNC", "PID", "ID", "CHECK", "SLOT", "LED", "NEC", "REPEAT" };     //v1.01j6
  uint32 k, i, color, rate = la_got_rate ? la_got_rate : 1, pc = la_proto_color(la_proto);
  uint32 ref = (la_trig_pos != LA_NO_TRIG) ? la_trig_pos : 0;
  char   t[100], v[32], *p;

  la_val_list = 1;     //v1.01j7: HEX as 0xYY in the List

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 0, 799, 479);

  //Right panel
  display_set_fg_color(0x00101010);
  display_fill_rect(718, 0, 81, 479);

  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(LT_PB_X, 6, LT_PB_W, 36, 3);
  display_set_fg_color(0x00E08080);
  display_draw_rounded_rect(LT_PB_X, 6, LT_PB_W, 36, 3);
  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(LT_PB_X + (LT_PB_W / 2) - (la_text_w("Close") / 2), 16, (int8 *)"Close");

#if 0 //v1.01j6: the buttons and colours of the scope's List
  la_lt_pbutton(LT_Y_FMT,    "Data",   fmts[la_fmt & 3], pc, 0);
  la_lt_pbutton(LT_Y_FILT,   "Filter", filts[la_lt_filter % 3], pc, la_lt_filter != 0);
  la_lt_pbutton(LT_Y_TOP,    "Go to",  "Top", pc, 0);
  la_lt_pbutton(LT_Y_END,    "Go to",  "End", pc, 0);
  la_lt_pbutton(LT_Y_LOG,    "Show",   "Log", 0x00808080, 0);
  la_lt_pbutton(LT_Y_TRACES, "Show",   "Traces", 0x00808080, 0);
#endif
  la_lt_pbutton(LT6_Y_ADDR, "Addr",   (la_fmt_addr <= 1) ? "HEX" : fmts[la_fmt_addr & 3], ORANGE_COLOR, 0);     //v1.01j7: HEX (shown 0xYY)
  la_lt_pbutton(LT6_Y_DATA, "Data",   (la_fmt <= 1) ? "HEX" : fmts[la_fmt & 3], 0x0060B0FF, 0);
  la_lt_pbutton(LT6_Y_CHIP, "Chip",   la_lt_chipon ? "Auto" : "Off", 0x0040C040, 0);
  la_lt_pbutton(LT6_Y_NEXT, "Next",   (la_proto == LA_PROTO_I2C) ? "NACK" : "error", YELLOW_COLOR, 0);
  la_lt_pbutton(LT6_Y_FILT, "Filter", filts[la_lt_filter % 3], 0x00C0C0C0, la_lt_filter != 0);
  la_lt_pbutton(LT6_Y_SAVE, "Save",   "List", 0x0060A0FF, 0);
  la_lt_pbutton(LT6_Y_LOAD, "Load",   "List", 0x0060D060, 0);

  //Title frame: protocol, number of events, the signals and their channels
  display_set_fg_color(pc);
  display_draw_rounded_rect(2, 4, LT_W + 10, 42, 3);
  p = la_cat(t, la_proto_name(la_proto));
  p = la_cat(p, "   ");
  p = la_catu(p, la_lt_n);
  p = la_cat(p, (la_lt_n == la_nev) ? " events" : " shown of ");

  if(la_lt_n != la_nev)
  {
    p = la_catu(p, la_nev);
    p = la_cat(p, " events");
  }

  for(k = 0; k < la_proto_signals(la_proto); k++)
  {
    if(la_map[la_proto][k] == LA_NONE)
      continue;

    p = la_cat(p, "   ");
    p = la_cat(p, la_signal_name(la_proto, k));
    p = la_cat(p, " D");
    p = la_catu(p, la_map[la_proto][k]);
  }

  if(la_ev_full)
    p = la_cat(p, "   FULL");

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(10, 8, (int8 *)t);

  //v1.01j6: Edit name / Delete name of a marked register row (as the scope's List), else the last status
  {
    uint32 dev, reg;

    if(la_lt_regrow(la_lt_mark, &dev, &reg))
    {
      la_button(LT6_EDIT_X, 6, LT6_BTN_W, 24, "Edit name", 0x00303030, 0x0060D060);

      if(la_chip_reg(dev, reg))
        la_button(LT6_DEL_X, 6, LT6_BTN_W, 24, "Delete name", 0x00303030, RED_COLOR);
    }
    else if(la_lt_coderow(la_lt_mark, &dev, &reg))     //v1.01j7: dev = code, reg = IR address
    {
      la_button(LT6_EDIT_X, 6, LT6_BTN_W, 24, "Edit name", 0x00303030, 0x0060D060);

      if(la_name_of(dev, reg))
        la_button(LT6_DEL_X, 6, LT6_BTN_W, 24, "Delete name", 0x00303030, RED_COLOR);
    }
    else if(la_lt_status[0])
    {
      display_set_font(&font_0);
      display_set_fg_color(YELLOW_COLOR);
      display_text(LT6_EDIT_X, 8, (int8 *)la_lt_status);
    }
  }

  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
  display_text(LT_X_NUM, 28, (int8 *)"#");
  display_text(LT_X_TIME, 28, (int8 *)((la_trig_pos != LA_NO_TRIG) ? "Time (trigger)" : "Time"));
  display_text(LT_X_EVENT, 28, (int8 *)"Event");
  display_text(LT_X_VALUE, 28, (int8 *)"Value");
  display_text(LT_X_INFO, 28, (int8 *)"Info");

  if(!la_lt_n)
  {
    display_set_fg_color(0x00A0A0A0);
    display_text(LT_X_NUM, LT_Y0 + 8, (int8 *)(LA_PROTO_DECODED(la_proto) ? "No decoded data (Decoder: the signals, then Capture)" :
                                                                         "This protocol is not decoded yet (I2C, UART, SPI are)"));
  }

  for(k = 0; (k < LT_ROWS) && ((top + k) < la_lt_n); k++)
  {
    const LA_EV *ev;
    uint32 y = LT_Y0 + (k * LT_ROW_H);
    float  dt;

    i  = la_lt_idx[top + k];
    ev = &la_ev[i];

    //Row stripes as the List
    if(k & 1)
    {
      display_set_fg_color(0x00101418);
      display_fill_rect(2, y, LT_W, LT_ROW_H - 1);
    }

    //v1.01j6: the marked row
    if((int32)(top + k) == la_lt_mark)
    {
      display_set_fg_color(0x00403010);
      display_fill_rect(2, y, LT_W, LT_ROW_H - 1);
    }

    color = la_ev_text(ev, 0, v);

    display_set_fg_color(0x00909090);
    la_catu(t, i + 1);
    display_text(LT_X_NUM, y + 2, (int8 *)t);

    p = t;
    dt = ((ev->s >= ref) ? (float)(ev->s - ref) : (float)(ref - ev->s)) / (float)rate;

    if(ev->s < ref)
      *p++ = '-';

    la_cat_time(p, dt);
    display_set_fg_color(WHITE_COLOR);
    display_text(LT_X_TIME, y + 2, (int8 *)t);

    p = la_cat(t, (ev->type < (sizeof(names) / sizeof(names[0]))) ? names[ev->type] : "?");

    if(ev->type == LA_EVT_UART)
      la_cat(p, ev->sig ? " TX" : " RX");

#if 0 //v1.01j6: the event in the colour of its kind (as the List)
    display_set_fg_color(pc);
#endif
    display_set_fg_color((ev->type == LA_EVT_START) || (ev->type == LA_EVT_RESTART) || (ev->type == LA_EVT_RESET) || (ev->type == LA_EVT_BREAK) ||
                         (ev->type == LA_EVT_CS_ON) ? GREEN_COLOR :
                         (ev->type == LA_EVT_STOP) || (ev->type == LA_EVT_CS_OFF) || (ev->type == LA_EVT_ADDR) || (ev->type == LA_EVT_PID) ||
                         (ev->type == LA_EVT_CANID) ? ORANGE_COLOR : (ev->flags ? color : pc));
    display_text(LT_X_EVENT, y + 2, (int8 *)t);

    p = la_cat(t, v);

    if(ev->type == LA_EVT_SPI)
    {
      la_ev_text(ev, 1, v);
      p = la_cat(p, " / ");
      p = la_cat(p, v);
    }

    display_set_fg_color(color);
    display_text(LT_X_VALUE, y + 2, (int8 *)t);

    //Info: chip, register, errors
    t[0] = 0;
    p = t;

    if(!la_lt_chipon)     //v1.01j6: Chip Off: no names
      ;
    else if(ev->type == LA_EVT_ADDR)
    {
      const char *cn = la_chip_name(ev->v >> 1);

      if(cn)
        p = la_cat(p, cn);
    }
    else if((ev->type == LA_EVT_DATA) && i && (la_ev[i - 1].type == LA_EVT_ADDR) && !(la_ev[i - 1].v & 1))
    {
      const char *rn = la_chip_reg(la_ev[i - 1].v >> 1, ev->v);

      if(rn)
        p = la_cat(la_cat(p, "reg "), rn);
    }

    //v1.01j7: names of \chips (LIN / CAN ID, 1-Wire / SPI command) and \ir_remotes (IR key)
    if(la_lt_chipon)
    {
      const char *nm = la_ev_name(i);

      if(nm)
        p = la_cat(p, nm);
    }

    if(ev->flags & LA_EVF_NACK)   p = la_cat(p, " NACK");
    if(ev->flags & LA_EVF_CRC)    p = la_cat(p, " check wrong");     //v1.01j6
    if(ev->flags & LA_EVF_PARITY) p = la_cat(p, " parity error");
    if(ev->flags & LA_EVF_FRAME)  p = la_cat(p, " frame error");
    if(ev->flags & LA_EVF_SHORT)  p = la_cat(p, " cut by CS");

    display_set_fg_color((ev->flags & ~LA_EVF_NACK) ? RED_COLOR : (ev->flags & LA_EVF_NACK) ? YELLOW_COLOR : 0x00C0C0C0);
    display_text(LT_X_INFO, y + 2, (int8 *)t);
  }

  //Scroll bar
  display_set_fg_color(0x00202020);
  display_fill_rect(706, LT_Y0, 6, LT_ROWS * LT_ROW_H);

  if(la_lt_n > LT_ROWS)
  {
    uint32 h = LT_ROWS * LT_ROW_H, bh = ((h * LT_ROWS) / la_lt_n) + 4, by = (h * top) / la_lt_n;

    if((by + bh) > h)
      by = h - bh;

    display_set_fg_color(pc);
    display_fill_rect(706, LT_Y0 + by, 6, bh);
  }

  la_val_list = 0;
  la_show(0, 0, 800, 480);
}
#endif
//v1.01j8: the List drawn as the scope's List: the right panel and the title band rounded (fill 0x101010 / 0x182028,
//edge 0x505860), the title in orange with the channels, NACK / error count at x 440, the column heads on DARKGREY,
//the rows of a transaction in one shade (0x202830 / 0x101418), a line and the number on the first row of each
//transaction, the event and value in the colours of the scope, the bottom band with the count, the hint and the rows
#define L8_EDGE         0x00505860
#define L8_BAND         0x00182028
#define L8_X_NUM        8
#define L8_X_TIME       56
#define L8_X_EVENT      120
#define L8_X_VALUE      192
#define L8_X_ACK        360
#define L8_X_INFO       452

static uint32 la_lt_trn[LA_EV_MAX];     //transaction number of each event (0 before the first)

//The first event of a transaction (as dec_ev_trn_start)
static uint32 la_trn_start(const LA_EV *ev)
{
  switch(ev->type)
  {
    case LA_EVT_START: case LA_EVT_RESET: case LA_EVT_BREAK: case LA_EVT_CS_ON: case LA_EVT_CANID: case LA_EVT_IR: case LA_EVT_IRREP:
      return(1);

    case LA_EVT_UART: case LA_EVT_LED:
      return(1);

    case LA_EVT_SPI:
      return(la_map[la_proto][3] == LA_NONE);     //SPI without CS: each word
  }

  return(0);
}

static void la_lt_number(void)
{
  uint32 i, n = 0;

  for(i = 0; i < la_nev; i++)
  {
    if(la_trn_start(&la_ev[i]))
      n++;

    la_lt_trn[i] = n;
  }
}

//Event colour as the scope's List
static uint32 la_l8_event_color(const LA_EV *ev)
{
  switch(ev->type)
  {
    case LA_EVT_START: case LA_EVT_RESTART: case LA_EVT_RESET: case LA_EVT_BREAK: case LA_EVT_CS_ON: return(GREEN_COLOR);
    case LA_EVT_STOP: case LA_EVT_CS_OFF: return(ORANGE_COLOR);
    case LA_EVT_ADDR: case LA_EVT_PID: case LA_EVT_CANID: return(ORANGE_COLOR);
    case LA_EVT_SYNC: return(LIGHTGREY_COLOR);
    case LA_EVT_CRC: return(0x00C080FF);
    case LA_EVT_UART: return(ev->sig ? 0x00FF6060 : 0x00FFFF00);     //RX / TX in the channel colours of the scope
    case LA_EVT_SLOT: return(ev->v2 ? 0x0060B0FF : ORANGE_COLOR);
    case LA_EVT_LED: return(0x00B0F060);
    case LA_EVT_IR: case LA_EVT_IRREP: return(0x00F08060);
    case LA_EVT_ERROR: return(RED_COLOR);
  }

  return(0x0060B0FF);
}

//Status column (Ack / Status) as the scope: text and colour
static const char *la_l8_status(const LA_EV *ev, uint32 *color)
{
  *color = GREEN_COLOR;

  if(ev->flags & (LA_EVF_PARITY | LA_EVF_FRAME | LA_EVF_CRC | LA_EVF_SHORT | LA_EVF_SLOW))
  {
    *color = RED_COLOR;
    return((ev->flags & LA_EVF_PARITY) ? "Parity" : (ev->flags & LA_EVF_FRAME) ? "Frame" : (ev->flags & LA_EVF_CRC) ? "Bad CRC" :
           (ev->flags & LA_EVF_SHORT) ? "Short" : "Slow");
  }

  if(ev->flags & LA_EVF_NACK)
  {
    *color = YELLOW_COLOR;
    return("NACK");
  }

  switch(ev->type)
  {
    case LA_EVT_ADDR: case LA_EVT_DATA:
      return((la_proto == LA_PROTO_I2C) ? "ACK" : "OK");

    case LA_EVT_PRESENCE: return("Presence");
    case LA_EVT_CRC:      return((la_proto == LA_PROTO_LIN) ? "Sum OK" : "CRC OK");
    case LA_EVT_UART: case LA_EVT_SPI: case LA_EVT_SLOT: case LA_EVT_LED: case LA_EVT_IR: case LA_EVT_PID: case LA_EVT_CANID:
      return("OK");
  }

  return("");
}

LA_NOINLINE static void la_lt_draw(uint32 top)
{
  static const char *const fmts[4]   = { "HEX", "HEX", "DEC", "BIN" };
  static const char *const filts[3]  = { "All", "Values", "Errors" };
  static const char *const title[LA_PROTOCOLS] = { "I2C transactions", "UART bytes", "SPI frames", "1-Wire resets", "LIN frames",
                                                   "CAN frames", "DMX packets", "WS2812 frames", "IR frames" };
  static const char *const names[]   = { "", "START", "RESTART", "STOP", "ADDR", "DATA", "", "SPI", "CS", "/CS", "ERROR",
                                         "RESET", "PRESENCE", "BREAK", "SYNC", "PID", "ID", "CHECK", "SLOT", "LED", "FRAME", "REPEAT" };
  uint32 k, i, color, rate = la_got_rate ? la_got_rate : 1, nerr = 0, real = 0, ntr = 0;
  uint32 ref = (la_trig_pos != LA_NO_TRIG) ? la_trig_pos : 0;
  int32  tx;
  char   t[100], v[32], *p;
  const char *tn;

  la_val_list = 1;
  la_lt_number();

  for(i = 0; i < la_nev; i++)
  {
    if(la_ev[i].flags)
    {
      nerr++;

      if(la_ev[i].flags & ~LA_EVF_NACK)
        real = 1;
    }
  }

  ntr = la_nev ? la_lt_trn[la_nev - 1] : 0;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 0, 799, 479);

  //Frame: right panel and title band
  display_set_fg_color(0x00101010);
  display_fill_rounded_rect(720, 2, 78, 476, 3);
  display_set_fg_color(L8_EDGE);
  display_draw_rounded_rect(720, 2, 78, 476, 3);
  display_set_fg_color(L8_BAND);
  display_fill_rounded_rect(2, 2, 716, 26, 3);
  display_set_fg_color(L8_EDGE);
  display_draw_rounded_rect(2, 2, 716, 26, 3);

  //Title and channels
  display_set_font(&font_3);
  display_set_fg_color(ORANGE_COLOR);
  tn = title[la_proto % LA_PROTOCOLS];
  display_text(10, 7, (int8 *)tn);
  tx = 10 + la_text_w(tn) + 16;

  p = t;
  *p = 0;

  for(k = 0; k < la_proto_signals(la_proto); k++)
  {
    if(la_map[la_proto][k] == LA_NONE)
      continue;

    if(p != t)
      p = la_cat(p, ", ");

    p = la_cat(la_cat(p, la_signal_name(la_proto, k)), " = D");
    p = la_catu(p, la_map[la_proto][k]);
  }

  display_set_font(&font_0);
  display_set_fg_color(WHITE_COLOR);
  display_text(tx, 9, (int8 *)t);

  //Right panel buttons (as the scope)
  display_set_fg_color(0x00A03030);
  display_fill_rounded_rect(LT_PB_X, 6, LT_PB_W, 36, 3);
  display_set_fg_color(0x00E08080);
  display_draw_rounded_rect(LT_PB_X, 6, LT_PB_W, 36, 3);
  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(LT_PB_X + (LT_PB_W / 2) - (la_text_w("Close") / 2), 16, (int8 *)"Close");

  if((la_proto == LA_PROTO_I2C) || (la_proto == LA_PROTO_IR) || (la_proto == LA_PROTO_CAN))
    la_lt_pbutton(LT6_Y_ADDR, "Addr", fmts[la_fmt_addr & 3], ORANGE_COLOR, 0);
  else if(la_proto == LA_PROTO_LIN)
    la_lt_pbutton(LT6_Y_ADDR, "PID", fmts[la_fmt_addr & 3], ORANGE_COLOR, 0);

  la_lt_pbutton(LT6_Y_DATA, "Data", fmts[la_fmt & 3], 0x0060B0FF, 0);

  if(la_proto == LA_PROTO_I2C)
    la_lt_pbutton(LT6_Y_CHIP, "Chip", (la_chip_choice == 0) ? "Auto" : (la_chip_choice == 1) ? "Off" : la_chip_short_of(la_chip_choice - 2), 0x0040C040, 0);
  else
    la_lt_pbutton(LT6_Y_CHIP, "Chip", la_lt_chipon ? "Auto" : "Off", 0x0040C040, 0);

  la_lt_pbutton(LT6_Y_NEXT, "Next", (la_proto == LA_PROTO_I2C) ? "NACK" : "error", YELLOW_COLOR, 0);
  la_lt_pbutton(LT6_Y_FILT, "Filter", filts[la_lt_filter % 3], 0x00C0C0C0, 0);
  la_lt_pbutton(LT6_Y_SAVE, "Save", "List", 0x0060A0FF, 0);
  la_lt_pbutton(LT6_Y_LOAD, "Load", "List", 0x0060D060, 0);

  //Status / count at x 440, or the name buttons of the marked row
  {
    uint32 dev, reg;

    if(la_lt_regrow(la_lt_mark, &dev, &reg) || la_lt_coderow(la_lt_mark, &dev, &reg))
    {
      la_button(LT6_EDIT_X, 3, LT6_BTN_W, 24, "Edit name", 0x00303030, 0x0060D060);

      if(la_lt_regrow(la_lt_mark, &dev, &reg) ? (la_chip_reg(dev, reg) != 0) : (la_name_of(dev, reg) != 0))
        la_button(LT6_DEL_X, 3, LT6_BTN_W, 24, "Delete name", 0x00303030, RED_COLOR);
    }
    else
    {
      display_set_font(&font_3);

      if(la_lt_status[0])
      {
        display_set_fg_color(YELLOW_COLOR);
        display_text(440, 7, (int8 *)la_lt_status);
      }
      else
      {
        p = la_catu(la_cat(t, (la_proto == LA_PROTO_I2C) ? "NACK " : "Errors "), nerr);

        if((la_proto == LA_PROTO_UART) && la_uart_used)
          la_cat(la_catu(la_cat(p, "  ~"), la_uart_used), " Bd");

        display_set_fg_color(real ? RED_COLOR : nerr ? YELLOW_COLOR : LIGHTGREY_COLOR);
        display_text(440, 7, (int8 *)t);
      }
    }
  }

  //Column heads
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(4, LT_Y0 - 22, LT_W, 20);
  display_set_font(&font_0);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_text(L8_X_NUM, LT_Y0 - 20, (int8 *)"#");
  display_text(L8_X_TIME, LT_Y0 - 20, (int8 *)"Time");
  display_text(L8_X_EVENT, LT_Y0 - 20, (int8 *)((la_proto == LA_PROTO_UART) ? "Line" : "Event"));
  display_text(L8_X_VALUE, LT_Y0 - 20, (int8 *)"Value");
  display_text(L8_X_ACK, LT_Y0 - 20, (int8 *)((la_proto == LA_PROTO_I2C) ? "Ack" : "Status"));
  display_text(L8_X_INFO, LT_Y0 - 20, (int8 *)((la_proto == LA_PROTO_UART) ? "Char" : "Info"));

  if(!la_lt_n)
  {
    display_set_fg_color(LIGHTGREY_COLOR);
    display_text(10, LT_Y0 + 10, (int8 *)"No decoded data in the record (Decoder: the protocol and its channels, then Capture)");
  }

  //Rows
  for(k = 0; (k < LT_ROWS) && ((top + k) < la_lt_n); k++)
  {
    const LA_EV *ev;
    uint32 y = LT_Y0 + (k * LT_ROW_H), sc;
    const char *st;
    float  dt;

    i  = la_lt_idx[top + k];
    ev = &la_ev[i];

    display_set_fg_color((la_lt_trn[i] & 1) ? 0x00202830 : 0x00101418);
    display_fill_rect(4, y, LT_W, LT_ROW_H);

    if((int32)(top + k) == la_lt_mark)
    {
      display_set_fg_color(0x00403010);
      display_fill_rect(4, y, LT_W, LT_ROW_H);
    }

    //The first row of a transaction: a line and its number
    if(la_trn_start(ev))
    {
      display_set_fg_color(LIGHTGREY_COLOR);
      display_draw_horz_line(y, 4, 4 + LT_W - 1);
      display_set_fg_color(WHITE_COLOR);
      la_catu(t, la_lt_trn[i]);
      display_text(L8_X_NUM, y + 2, (int8 *)t);
    }

    //Time
    p = t;
    dt = ((ev->s >= ref) ? (float)(ev->s - ref) : (float)(ref - ev->s)) / (float)rate;

    if(ev->s < ref)
      *p++ = '-';

    la_cat_time(p, dt);
    display_set_fg_color(LIGHTGREY_COLOR);
    display_text(L8_X_TIME, y + 2, (int8 *)t);

    //Event
    display_set_fg_color(la_l8_event_color(ev));

    if(ev->type == LA_EVT_UART)
      display_text(L8_X_EVENT, y + 2, (int8 *)(ev->sig ? "TX" : "RX"));
    else
      display_text(L8_X_EVENT, y + 2, (int8 *)((ev->type < (sizeof(names) / sizeof(names[0]))) ? names[ev->type] : "?"));

    //Value
    color = la_ev_text(ev, 0, v);
    p = la_cat(t, v);

    if(ev->type == LA_EVT_SPI)
    {
      la_ev_text(ev, 1, v);
      p = la_cat(la_cat(p, " / "), v);
    }

    display_set_fg_color((ev->type == LA_EVT_ADDR) || (ev->type == LA_EVT_PID) || (ev->type == LA_EVT_CANID) ? ORANGE_COLOR :
                         (color == WHITE_COLOR) ? 0x0060B0FF : color);
    display_text(L8_X_VALUE, y + 2, (int8 *)t);

    //Ack / status
    st = la_l8_status(ev, &sc);

    if(st[0])
    {
      display_set_fg_color(sc);
      display_text(L8_X_ACK, y + 2, (int8 *)st);
    }

    //Info: chip, register, names (\chips, \ir_remotes); UART: the character
    t[0] = 0;
    p = t;

    if(ev->type == LA_EVT_UART)
    {
      if((ev->v >= 32) && (ev->v < 127))
      {
        *p++ = '\'';
        *p++ = ev->v;
        *p++ = '\'';
        *p = 0;
      }
    }
    else if(la_lt_chipon && (ev->type == LA_EVT_ADDR))
    {
      const char *cn = la_chip_name(ev->v >> 1);

      if(cn)
        p = la_cat(p, cn);
    }
    else if(la_lt_chipon && (ev->type == LA_EVT_DATA) && i && (la_ev[i - 1].type == LA_EVT_ADDR) && !(la_ev[i - 1].v & 1) && (la_proto == LA_PROTO_I2C))
    {
      const char *rn = la_chip_reg(la_ev[i - 1].v >> 1, ev->v);

      if(rn)
        p = la_cat(la_cat(p, "reg "), rn);
    }
    else if(la_lt_chipon)
    {
      const char *nm = la_ev_name(i);

      if(nm)
        p = la_cat(p, nm);
    }

    if(t[0])
    {
      display_set_fg_color(WHITE_COLOR);
      display_text(L8_X_INFO, y + 2, (int8 *)t);
    }
  }

  //Table edge, scroll bar and the bottom band
  display_set_fg_color(L8_EDGE);
  display_draw_rounded_rect(2, 29, 716, 426, 3);

  if(la_lt_n > LT_ROWS)
  {
    uint32 h = LT_ROWS * LT_ROW_H, bh = ((h * LT_ROWS) / la_lt_n) + 4, by = (h * top) / la_lt_n;

    if((by + bh) > h)
      by = h - bh;

    display_set_fg_color(0x00202020);
    display_fill_rect(708, LT_Y0, 5, h);
    display_set_fg_color(la_proto_color(la_proto));
    display_fill_rect(708, LT_Y0 + by, 5, bh);
  }

  display_set_fg_color(L8_BAND);
  display_fill_rounded_rect(2, 456, 716, 22, 3);
  display_set_fg_color(L8_EDGE);
  display_draw_rounded_rect(2, 456, 716, 22, 3);
  display_set_font(&font_0);

  {
    char   c[16];
    uint32 w;
    const char *noun = tn;

    while(*noun && (*noun != ' '))
      noun++;

    if(*noun)
      noun++;

    la_catu(c, ntr);
    w = la_len(c);
    display_set_fg_color(WHITE_COLOR);
    display_text(10, 459, (int8 *)c);
    display_set_fg_color(LIGHTGREY_COLOR);
    display_text(10 + ((w + 1) * 8), 459, (int8 *)noun);

    display_set_fg_color(0x00606060);
    display_text(2 + (716 / 2) - (24 * 4), 459, (int8 *)"Drag up / down to scroll");

    if(la_lt_n)
    {
      uint32 last = ((top + LT_ROWS) < la_lt_n) ? (top + LT_ROWS) : la_lt_n;

      p = la_catu(t, top + 1);
      *p++ = '-';
      p = la_catu(p, last);
      p = la_cat(p, " / ");
      la_catu(p, la_lt_n);
      display_set_fg_color(LIGHTGREY_COLOR);
      display_text(2 + 716 - 8 - (la_len(t) * 8), 459, (int8 *)t);
    }
  }

  la_val_list = 0;
  la_show(0, 0, 800, 480);
}

//v1.01j6: Save List: the shown rows (the filter) as text into \protocol_log\la\la_<protocol>_NNN.txt; Load List: a viewer
//of these files (Prev, Next, Delete) as the scope's List has it

#define LA_LT_DIR       "\\protocol_log\\la"

#if 0 //v1.01j7: longer names (the scope's files) in the folder of the protocol
static char   la_lt_files[32][16];
#endif
static char   la_lt_files[32][48];
static char   la_lt_dir[40];            //v1.01j7: \protocol_log\<protocol> as the scope (i2c, uart, spi, ow, lin, can, dmx, ws2812, ir)

static void la_lt_dir_set(void)
{
  static const char *const sub[LA_PROTOCOLS] = { "i2c", "uart", "spi", "ow", "lin", "can", "dmx", "ws2812", "ir" };

  la_cat(la_cat(la_lt_dir, "\\protocol_log\\"), sub[la_proto % LA_PROTOCOLS]);
}

//v1.01j7: the .txt files of la_lt_dir (the scope's and the analyzer's), names descending (newest first)
static uint32 la_list48(char names[][48], uint32 max)
{
  DIR     dir;
  FILINFO fno;
  uint32  n = 0, i, j, k, len;
  char    t[48];

  if(f_opendir(&dir, la_lt_dir) != FR_OK)
    return(0);

  while((n < max) && (f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    len = la_len(fno.fname);

    if((fno.fattrib & AM_DIR) || (len < 5) || (len > 47) || ((fno.fname[len - 3] | 0x20) != 't') || ((fno.fname[len - 2] | 0x20) != 'x') ||
       ((fno.fname[len - 1] | 0x20) != 't'))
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
static uint32 la_lt_nfiles = 0;

#if 0 //v1.01j7: the rows are written as the scope's List (la_lt_save)
//A row as one text line
static void la_lt_line(uint32 r, char *t)
{
  static const char *const names[] = { "", "START", "RESTART", "STOP", "ADDRESS", "DATA", "UART", "SPI", "CS on", "CS off", "ERROR",
                                       "RESET", "PRESENCE", "BREAK", "SYNC", "PID", "ID", "CHECK", "SLOT", "LED", "NEC", "REPEAT" };
  uint32 i = la_lt_idx[r], rate = la_got_rate ? la_got_rate : 1;
  uint32 ref = (la_trig_pos != LA_NO_TRIG) ? la_trig_pos : 0;
  const LA_EV *ev = &la_ev[i];
  char   v[32], *p = t;
  float  dt = ((ev->s >= ref) ? (float)(ev->s - ref) : (float)(ref - ev->s)) / (float)rate;

  p = la_cat(la_catu(p, i + 1), ";");

  if(ev->s < ref)
    *p++ = '-';

  p = la_cat(la_cat_time(p, dt), ";");
  p = la_cat(p, (ev->type < (sizeof(names) / sizeof(names[0]))) ? names[ev->type] : "?");

  if(ev->type == LA_EVT_UART)
    p = la_cat(p, ev->sig ? " TX" : " RX");

  la_ev_text(ev, 0, v);
  p = la_cat(la_cat(p, ";"), v);

  if(ev->type == LA_EVT_SPI)
  {
    la_ev_text(ev, 1, v);
    p = la_cat(la_cat(p, " / "), v);
  }

  p = la_cat(p, ";");

  if(ev->type == LA_EVT_ADDR)
  {
    const char *cn = la_chip_name(ev->v >> 1);

    if(cn)
      p = la_cat(p, cn);
  }

  if(ev->flags & LA_EVF_NACK)   p = la_cat(p, " NACK");
  if(ev->flags & LA_EVF_PARITY) p = la_cat(p, " parity error");
  if(ev->flags & LA_EVF_FRAME)  p = la_cat(p, " frame error");
  if(ev->flags & LA_EVF_CRC)    p = la_cat(p, " check wrong");

  la_cat(p, "\r\n");
}
#endif

#if 0 //v1.01j7: in the format and the folder of the scope's List (Load in the scope shows it)
static void la_lt_save(void)
{
  DIR     dir;
  FILINFO fno;
  FIL     f;
  UINT    w;
  char    path[64], t[160], *p;
  uint32  r, n, k, max = 0, ok = 1;
  const char *pn = la_proto_name(la_proto);

  f_mkdir("\\protocol_log");
  f_mkdir(LA_LT_DIR);

  //Next number
  if(f_opendir(&dir, LA_LT_DIR) == FR_OK)
  {
    while((f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
    {
      for(k = la_len(fno.fname); k && (fno.fname[k - 1] != '_'); k--);

      for(n = 0; (fno.fname[k] >= '0') && (fno.fname[k] <= '9'); k++)
        n = (n * 10) + (fno.fname[k] - '0');

      if(n > max)
        max = n;
    }

    f_closedir(&dir);
  }

  p = la_cat(path, LA_LT_DIR "\\la_");

  for(k = 0; pn[k] && (k < 6); k++)
    *p++ = ((pn[k] >= 'A') && (pn[k] <= 'Z')) ? (pn[k] + 32) : ((pn[k] == '-') ? '_' : pn[k]);

  *p++ = '_';
  n = max + 1;

  if(n < 100) *p++ = '0';
  if(n < 10)  *p++ = '0';

  p = la_catu(p, n);
  la_cat(p, ".txt");

  if(f_open(&f, path, FA_CREATE_NEW | FA_WRITE) != FR_OK)
  {
    la_cat(la_lt_status, "Save failed");
    return;
  }

  p = la_cat(t, "# ");
  p = la_cat(p, pn);
  p = la_cat(p, " ");
  p = la_cat_rate(p, la_got_rate);
  la_cat(p, "\r\n#;time;event;value;info\r\n");
  ok = (f_write(&f, t, la_len(t), &w) == FR_OK);

  for(r = 0; ok && (r < la_lt_n); r++)
  {
    la_lt_line(r, t);
    ok = (f_write(&f, t, la_len(t), &w) == FR_OK);
  }

  f_close(&f);

  la_cat(la_cat(la_lt_status, ok ? "Saved " : "Save failed "), path + 17);
}
#endif
//v1.01j7: Save List as the scope (decoder.c dec_list_save): \protocol_log\<protocol>\<Protocol>_LA_NNN.txt, the header
//"name: value" lines, an empty line, "#,Time,Event,Value,Ack,Info" and the rows as CSV fields
static void la_lt_put(FIL *f, const char *t, uint32 *ok)
{
  UINT w;

  if(*ok)
    *ok = (f_write(f, t, la_len(t), &w) == FR_OK);
}

static void la_lt_put2(FIL *f, const char *name, const char *value, uint32 *ok)
{
  la_lt_put(f, name, ok);
  la_lt_put(f, ": ", ok);
  la_lt_put(f, value, ok);
  la_lt_put(f, "\r\n", ok);
}

//A CSV field: in quotes when it holds a comma or a quote (as dec_put_field)
static void la_lt_field(FIL *f, const char *v, uint32 last, uint32 *ok)
{
  char   b[100], *p = b;
  uint32 q = 0, i;

  for(i = 0; v[i]; i++)
    if((v[i] == ',') || (v[i] == '"'))
      q = 1;

  if(q) *p++ = '"';

  for(i = 0; v[i] && (p < (b + 94)); i++)
  {
    if(v[i] == '"')
      *p++ = '"';

    *p++ = v[i];
  }

  if(q) *p++ = '"';

  *p++ = last ? '\r' : ',';

  if(last)
    *p++ = '\n';

  *p = 0;
  la_lt_put(f, b, ok);
}

static void la_lt_save(void)
{
  static const char *const names[] = { "", "START", "RESTART", "STOP", "ADDRESS", "DATA", "UART", "SPI", "CS on", "CS off", "ERROR",
                                       "RESET", "PRESENCE", "BREAK", "SYNC", "PID", "ID", "CHECK", "SLOT", "LED", "NEC", "REPEAT" };
  FIL    f;
  char   path[80], t[100], v[32], *p;
  uint32 r, k, num, ok = 1, rate = la_got_rate ? la_got_rate : 1, ref = (la_trig_pos != LA_NO_TRIG) ? la_trig_pos : 0;
  FRESULT res = FR_OK;

  la_lt_dir_set();
  f_mkdir("\\protocol_log");
  f_mkdir(la_lt_dir);

  for(num = 1; num < 1000; num++)
  {
    p = la_cat(la_cat(la_cat(path, la_lt_dir), "\\"), la_proto_name(la_proto));
    p = la_cat(p, "_LA_");
    *p++ = '0' + ((num / 100) % 10);
    *p++ = '0' + ((num / 10) % 10);
    *p++ = '0' + (num % 10);
    la_cat(p, ".txt");

    res = f_open(&f, path, FA_CREATE_NEW | FA_WRITE);

    if(res != FR_EXIST)
      break;
  }

  if(res != FR_OK)
  {
    la_cat(la_lt_status, "Save failed");
    return;
  }

  la_val_list = 1;

  la_cat(la_cat(t, VERSION_STRING), " (logic analyzer)");
  la_lt_put2(&f, "Decoder list", t, &ok);
  la_lt_put2(&f, "Protocol", la_proto_name(la_proto), &ok);

  //Channels: SDA = D1  SCL = D2
  p = t;
  *p = 0;

  for(k = 0; k < la_proto_signals(la_proto); k++)
  {
    if(la_map[la_proto][k] == LA_NONE)
      continue;

    p = la_cat(la_cat(p, la_signal_name(la_proto, k)), " = D");
    p = la_cat(la_catu(p, la_map[la_proto][k]), "  ");
  }

  la_lt_put2(&f, "Channels", t, &ok);

  if(la_proto == LA_PROTO_UART)
  {
    p = la_cat(la_catu(t, la_uart_used), " baud 8");
    la_cat(p, (la_uart_par == 1) ? "E1" : (la_uart_par == 2) ? "O1" : "N1");
    la_lt_put2(&f, "UART", t, &ok);
  }
  else if(la_proto == LA_PROTO_SPI)
  {
    p = la_cat(t, "mode ");
    *p++ = '0' + (la_spi_mode & 3);
    la_cat(p, la_spi_lsb ? " LSB first 8 bit" : " MSB first 8 bit");
    la_lt_put2(&f, "SPI", t, &ok);
  }
  else if(la_proto == LA_PROTO_LIN)
    la_lt_put2(&f, "LIN", la_cat(la_catu(t, la_lin_bauds[la_lin_baud % LA_LIN_BAUDS]), " baud") ? t : t, &ok);
  else if(la_proto == LA_PROTO_CAN)
    la_lt_put2(&f, "CAN", la_cat(la_catu(t, la_can_bauds[la_can_baud % LA_CAN_BAUDS]), " bit/s, RX / TX") ? t : t, &ok);

  la_cat(la_catu(t, rate), " Sa/s");
  la_lt_put2(&f, "Sample rate", t, &ok);
  la_catu(t, la_lt_n);
  la_lt_put2(&f, "Rows", t, &ok);
  la_lt_put(&f, "\r\n#,Time,Event,Value,Ack,Info\r\n", &ok);

  for(r = 0; ok && (r < la_lt_n); r++)
  {
    uint32 i = la_lt_idx[r];
    const LA_EV *ev = &la_ev[i];
    float  dt = ((ev->s >= ref) ? (float)(ev->s - ref) : (float)(ref - ev->s)) / (float)rate;

    la_catu(t, i + 1);
    la_lt_field(&f, t, 0, &ok);

    p = t;

    if(ev->s < ref)
      *p++ = '-';

    la_cat_time(p, dt);
    la_lt_field(&f, t, 0, &ok);

    p = la_cat(t, (ev->type < (sizeof(names) / sizeof(names[0]))) ? names[ev->type] : "?");

    if(ev->type == LA_EVT_UART)
      la_cat(p, ev->sig ? " TX" : " RX");

    la_lt_field(&f, t, 0, &ok);

    la_ev_text(ev, 0, v);
    p = la_cat(t, v);

    if(ev->type == LA_EVT_SPI)
    {
      la_ev_text(ev, 1, v);
      la_cat(la_cat(p, " / "), v);
    }

    la_lt_field(&f, t, 0, &ok);
    la_lt_field(&f, (ev->type == LA_EVT_DATA) && (la_proto == LA_PROTO_I2C) ? ((ev->flags & LA_EVF_NACK) ? "NACK" : "ACK") : "", 0, &ok);

    //Info
    p = t;
    *p = 0;

    if(ev->type == LA_EVT_ADDR)
    {
      const char *cn = la_chip_name(ev->v >> 1);

      if(cn)
        p = la_cat(p, cn);
    }
    else
    {
      const char *nm = la_ev_name(i);

      if(nm)
        p = la_cat(p, nm);
    }

    if(ev->flags & LA_EVF_PARITY) p = la_cat(p, " parity error");
    if(ev->flags & LA_EVF_FRAME)  p = la_cat(p, " frame error");
    if(ev->flags & LA_EVF_CRC)    p = la_cat(p, " check wrong");

    la_lt_field(&f, t, 1, &ok);
  }

  la_val_list = 0;
  f_close(&f);

  la_cat(la_cat(la_lt_status, ok ? "Saved " : "Save failed "), path + 14);     //without \protocol_log
}

static void la_lt_file_text(uint32 i, char *t1, char *t2)
{
  la_cat(t1, la_lt_files[i]);
  (void)t2;
}

//Viewer of a saved List: the lines with up / down drag, Prev / Next file, Delete (Sure?), Close
#define LA_LV_BUF       32768

static char la_lv_buf[LA_LV_BUF];

static void la_lt_view(uint32 fi)
{
  FIL    f;
  UINT   br;
  char   path[96];     //v1.01j7: 96 (longer names)
  uint32 top = 0, nl, i, k, del = 0, x, y;
  int32  y0, dy, last;
  const char *lines[LT_ROWS];

  while(1)
  {
    //Read the file
    la_cat(la_cat(la_cat(path, la_lt_dir), "\\"), la_lt_files[fi]);     //v1.01j7: la_lt_dir
    br = 0;

    if(f_open(&f, path, FA_READ) == FR_OK)
    {
      f_read(&f, la_lv_buf, LA_LV_BUF - 1, &br);
      f_close(&f);
    }

    la_lv_buf[br] = 0;

    for(nl = 0, i = 0; i < br; i++)
      if(la_lv_buf[i] == '\n')
        nl++;

    top = 0;
    del = 0;

    while(1)
    {
      char *c = la_lv_buf;

      //Draw: the lines from top
      display_set_screen_buffer(displaybuffertmp);
      display_set_fg_color(BLACK_COLOR);
      display_fill_rect(0, 0, 799, 479);
      display_set_fg_color(0x00101010);
      display_fill_rect(718, 0, 81, 479);

      display_set_fg_color(0x00A03030);
      display_fill_rounded_rect(LT_PB_X, 6, LT_PB_W, 36, 3);
      display_set_font(&font_3);
      display_set_fg_color(WHITE_COLOR);
      display_text(LT_PB_X + (LT_PB_W / 2) - (la_text_w("Close") / 2), 16, (int8 *)"Close");

      la_lt_pbutton(LT6_Y_ADDR, "Prev", "file", (fi > 0) ? 0x0060D060 : 0x00505050, 0);
      la_lt_pbutton(LT6_Y_DATA, "Next", "file", ((fi + 1) < la_lt_nfiles) ? 0x0060D060 : 0x00505050, 0);
      la_lt_pbutton(LT6_Y_LOAD, "Delete", del ? "Sure?" : "file", RED_COLOR, del);

      display_set_fg_color(0x0060D060);
      display_draw_rounded_rect(2, 4, LT_W + 10, 42, 3);
      display_text(10, 8, (int8 *)la_lt_files[fi]);

      for(k = 0; k < top; k++)
      {
        while(*c && (*c != '\n'))
          c++;

        if(*c)
          c++;
      }

      display_set_font(&font_0);

      for(k = 0; (k < LT_ROWS) && *c; k++)
      {
        char ln[88];
        uint32 m = 0;

        while(*c && (*c != '\n') && (*c != '\r') && (m < 87))
          ln[m++] = *c++;

        ln[m] = 0;

        while(*c && (*c != '\n'))
          c++;

        if(*c)
          c++;

        lines[k] = 0;
        display_set_fg_color((ln[0] == '#') ? 0x00808080 : WHITE_COLOR);
        display_text(8, LT_Y0 + (k * LT_ROW_H) + 2, (int8 *)ln);
      }

      (void)lines;
      la_show(0, 0, 800, 480);

      //Touch
      do
        tp_i2c_read_status();
      while(!havetouch);

      x = xtouch;
      y = ytouch;

      if(x >= 718)
      {
        tp_i2c_wait_for_touch_release();

        if(y < 46)
          return;

        if((y >= LT6_Y_ADDR) && (y < (LT6_Y_ADDR + LT_PB_H)) && (fi > 0))
        {
          fi--;
          break;
        }

        if((y >= LT6_Y_DATA) && (y < (LT6_Y_DATA + LT_PB_H)) && ((fi + 1) < la_lt_nfiles))
        {
          fi++;
          break;
        }

        if((y >= LT6_Y_LOAD) && (y < (LT6_Y_LOAD + LT_PB_H)))
        {
          if(!del)
          {
            del = 1;
            continue;
          }

          f_unlink(path);
          la_lt_nfiles = la_list48(la_lt_files, 32);     //v1.01j7

          if(!la_lt_nfiles)
            return;

          if(fi >= la_lt_nfiles)
            fi = la_lt_nfiles - 1;

          break;
        }

        del = 0;
        continue;
      }

      //Drag up / down
      y0 = y;
      last = 0;

      while(havetouch)
      {
        dy = (int32)ytouch - y0;

        if((dy / LT_ROW_H) != last)
        {
          int32 tn = (int32)top - ((dy / LT_ROW_H) - last);

          last = dy / LT_ROW_H;
          top = (tn < 0) ? 0 : ((uint32)tn > nl) ? nl : (uint32)tn;
          break;
        }

        tp_i2c_read_status();
      }
    }
  }
}

static void la_lt_load(void)
{
  int32 r;

#if 0 //v1.01j7: the folder of the protocol as the scope (its files and the analyzer's)
  la_lt_nfiles = la_sr_list_dir(LA_LT_DIR, ".txt", la_lt_files, 32);

  if(!la_lt_nfiles)
  {
    la_cat(la_lt_status, "No files in \\protocol_log\\la");
    return;
  }

  r = la_pick2("Load List (\\protocol_log\\la, newest first)", la_lt_nfiles, 3, 0xFFFF, 0, la_lt_file_text);
#endif
  char ttl[64];

  la_lt_dir_set();
  la_lt_nfiles = la_list48(la_lt_files, 32);

  if(!la_lt_nfiles)
  {
    la_cat(la_cat(la_lt_status, "No files in "), la_lt_dir);
    return;
  }

  la_cat(la_cat(la_cat(ttl, "Load List ("), la_lt_dir), ", scope and analyzer)");
  r = la_pick2(ttl, la_lt_nfiles, 2, 0xFFFF, 0, la_lt_file_text);

  if((r >= 0) && ((uint32)r < la_lt_nfiles))
    la_lt_view(r);
}

//The window; returns a button of the page to run next (0xFF none). Close: back to the traces.
LA_NOINLINE static uint32 la_table_window(void)
{
  int32  top, maxtop, y0, dy, last;
  uint32 x, y, moved, row;

  la_lt_filter_apply();
  la_lt_mark = -1;     //v1.01j6
  la_lt_status[0] = 0;

  //The first event at the shown part of the traces
  for(top = 0; ((uint32)top < la_lt_n) && (la_ev[la_lt_idx[top]].e < la_first); top++);

  maxtop = (la_lt_n > LT_ROWS) ? (int32)(la_lt_n - LT_ROWS) : 0;

  if(top > maxtop)
    top = maxtop;

  la_lt_draw(top);
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;

    //Right panel
    if(x >= 718)
    {
      tp_i2c_wait_for_touch_release();

      if(y < 46)
      {
        la_view = LA_VIEW_TRACES;
        return(0xFF);
      }

#if 0 //v1.01j6: the panel of the scope's List
      if((y >= LT_Y_FMT) && (y < (LT_Y_FMT + LT_PB_H)))
      {
        la_fmt = (la_fmt + 1) & 3;
        la_settings_save();
      }
      else if((y >= LT_Y_FILT) && (y < (LT_Y_FILT + LT_PB_H)))
      {
        la_lt_filter = (la_lt_filter + 1) % 3;
        la_lt_filter_apply();
        maxtop = (la_lt_n > LT_ROWS) ? (int32)(la_lt_n - LT_ROWS) : 0;
        top = 0;
      }
      else if((y >= LT_Y_TOP) && (y < (LT_Y_TOP + LT_PB_H)))
        top = 0;
      else if((y >= LT_Y_END) && (y < (LT_Y_END + LT_PB_H)))
        top = maxtop;
      else if((y >= LT_Y_LOG) && (y < (LT_Y_LOG + LT_PB_H)))
      {
        la_view = LA_VIEW_LOG;
        return(0xFF);
      }
      else if((y >= LT_Y_TRACES) && (y < (LT_Y_TRACES + LT_PB_H)))
      {
        la_view = LA_VIEW_TRACES;
        return(0xFF);
      }
#endif
      la_lt_status[0] = 0;

      if((y >= LT6_Y_ADDR) && (y < (LT6_Y_ADDR + LT_PB_H)))
        la_fmt_addr = la_fmt_next(la_fmt_addr);     //v1.01j7: HEX, DEC, BIN (was + 1)
      else if((y >= LT6_Y_DATA) && (y < (LT6_Y_DATA + LT_PB_H)))
        la_fmt = la_fmt_next(la_fmt);
      else if((y >= LT6_Y_CHIP) && (y < (LT6_Y_CHIP + LT_PB_H)))
      {
#if 0 //v1.01j8: I2C: the chip list as the scope (Auto, Off, the chips of \\chips\\i2c)
        la_lt_chipon ^= 1;
#endif
        if(la_proto == LA_PROTO_I2C)
        {
          int32 c = la_pick2("Chip (\\chips\\i2c)", 2 + la_chip_count(), 4, la_chip_choice, 0, la_chipsel_text);

          if((c >= 0) && (c < (int32)(2 + la_chip_count())))
          {
            la_chip_choice = c;
            la_lt_chipon = (c != 1);
          }
        }
        else
          la_lt_chipon ^= 1;
      }
      else if((y >= LT6_Y_NEXT) && (y < (LT6_Y_NEXT + LT_PB_H)))
      {
        //The next row with NACK / an error after the marked (or the top) one
        uint32 r = ((la_lt_mark >= 0) ? (uint32)la_lt_mark : (uint32)top) + 1;

        while((r < la_lt_n) && !la_ev[la_lt_idx[r]].flags)
          r++;

        if(r < la_lt_n)
        {
          la_lt_mark = r;
          top = ((int32)r > maxtop) ? maxtop : (int32)r;
        }
        else
          la_cat(la_lt_status, "No more");
      }
      else if((y >= LT6_Y_FILT) && (y < (LT6_Y_FILT + LT_PB_H)))
      {
        la_lt_filter = (la_lt_filter + 1) % 3;
        la_lt_filter_apply();
        maxtop = (la_lt_n > LT_ROWS) ? (int32)(la_lt_n - LT_ROWS) : 0;
        top = 0;
        la_lt_mark = -1;
      }
      else if((y >= LT6_Y_SAVE) && (y < (LT6_Y_SAVE + LT_PB_H)))
        la_lt_save();
      else if((y >= LT6_Y_LOAD) && (y < (LT6_Y_LOAD + LT_PB_H)))
        la_lt_load();

      la_settings_save();
      la_lt_draw(top);
      continue;
    }

    //v1.01j6: Edit name / Delete name in the title band
    if((y < 40) && (x >= LT6_EDIT_X))
    {
      uint32 dev, reg;

      tp_i2c_wait_for_touch_release();

      if(la_lt_regrow(la_lt_mark, &dev, &reg))
      {
        if(x < (LT6_EDIT_X + LT6_BTN_W))
        {
          char nm[LA_NAME_LEN + 1], ttl[48], *q;
          const char *old = la_chip_reg(dev, reg);

          nm[0] = 0;

          if(old)
            la_cat(nm, old);

          q = la_cat_val(la_cat(ttl, "Name of register "), reg, 8);
          q = la_cat(q, " of 0x");
          la_cathex(q, dev, 2);

          if(scope_text_keyboard(ttl, nm, LA_NAME_LEN) && nm[0])
            la_chip_reg_write(dev, reg, nm);
        }
        else if((x >= LT6_DEL_X) && (x < (LT6_DEL_X + LT6_BTN_W)) && la_chip_reg(dev, reg))
          la_chip_reg_write(dev, reg, 0);
      }
      //v1.01j7: LIN / CAN ID, IR key
      else if(la_lt_coderow(la_lt_mark, &dev, &reg))
      {
        if(x < (LT6_EDIT_X + LT6_BTN_W))
        {
          char nm[LA_NAME_LEN + 1], ttl[48], *q;
          const char *old = la_name_of(dev, reg);

          nm[0] = 0;

          if(old)
            la_cat(nm, old);

          q = la_cat(ttl, (la_proto == LA_PROTO_IR) ? "Name of the key 0x" : "Name of the ID 0x");
          la_cathex(q, dev, (dev > 0xFFF) ? 8 : (dev > 0xFF) ? 3 : 2);

          if(scope_text_keyboard(ttl, nm, LA_NAME_LEN) && nm[0])
            la_name_write(dev, reg, nm);
        }
        else if((x >= LT6_DEL_X) && (x < (LT6_DEL_X + LT6_BTN_W)) && la_name_of(dev, reg))
          la_name_write(dev, reg, 0);
      }

      la_lt_draw(top);
      continue;
    }

    //Rows: a drag scrolls, a tap shows the event in the traces
    y0 = y;
    last = 0;
    moved = 0;

    while(havetouch)
    {
      dy = (int32)ytouch - y0;

      if((dy > 6) || (dy < -6))
        moved = 1;

      if(moved && ((dy / LT_ROW_H) != last))
      {
        int32 tn = top - ((dy / LT_ROW_H) - last);

        last = dy / LT_ROW_H;

        if(tn < 0)
          tn = 0;

        if(tn > maxtop)
          tn = maxtop;

        if(tn != top)
        {
          top = tn;
          la_lt_draw(top);
        }
      }

      tp_i2c_read_status();
    }

    if(moved || (y0 < LT_Y0))
      continue;

    row = top + ((y0 - LT_Y0) / LT_ROW_H);

    //v1.01j6: the first tap marks the row (Edit name), a tap on the marked row shows it in the traces
    if((row < la_lt_n) && ((int32)row != la_lt_mark))
    {
      la_lt_mark = row;
      la_lt_status[0] = 0;
      la_lt_draw(top);
      continue;
    }

    if(row < la_lt_n)
    {
      const LA_EV *ev = &la_ev[la_lt_idx[row]];

      la_lt_mark = -1;
      la_cur_a = ev->s;
      la_first = (ev->s > (la_shown() / 2)) ? (ev->s - (la_shown() / 2)) : 0;
      la_limit_first();
      la_view = LA_VIEW_TRACES;
      return(0xFF);
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01j4: File window: Save .sr, Load .sr (list of \logic_rec), Speed test

static char   la_files[32][16];
static uint32 la_nfiles = 0;

static void la_file_text(uint32 i, char *t1, char *t2)
{
  la_cat(t1, la_files[i]);
  (void)t2;
}

static void la_after_load(void)
{
  la_post_capture();
  la_decode();
  la_cur_a = LA_NO_TRIG;
  la_cur_b = LA_NO_TRIG;
  la_first = 0;
  la_zoom  = 0;

  while((la_zoom < 15) && ((la_got_rate >> la_zoom) > 500000))
    la_zoom++;

  if(la_trig_pos != LA_NO_TRIG)
    la_first = (la_trig_pos > (la_shown() / 10)) ? (la_trig_pos - (la_shown() / 10)) : 0;

  la_limit_first();
  la_view = LA_VIEW_TRACES;
}

//v1.01k8: window of the supported analyzers (from More): VID:PID, channels, name, firmware file, the connected one green.
//Returns a tapped button at the top (0xFF = Close).
#if 0 //v1.01l0: scrolled by a finger (own analyzers of \logic\analyzers.txt), the own ones marked
LA_NOINLINE static uint32 la_analyzers_window(void)
{
  uint32 i, y, x;
  char   t[24], *p;
  const LA_FX2 *d;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(0x00101010);
  display_fill_rect(0, LA_INFO_Y, 799, 479 - LA_INFO_Y);
  display_set_fg_color(0x00606060);
  display_draw_rounded_rect(4, LA_INFO_Y + 2, 791, 479 - LA_INFO_Y - 4, 6);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(20, LA_INFO_Y + 10, (int8 *)"Supported analyzers (sigrok fx2lafw)");

  display_set_font(&font_2);
  display_set_fg_color(0x00808080);
  display_text(30,  LA_INFO_Y + 44, (int8 *)"VID:PID");
  display_text(130, LA_INFO_Y + 44, (int8 *)"Channels");
  display_text(220, LA_INFO_Y + 44, (int8 *)"Name");
  display_text(450, LA_INFO_Y + 44, (int8 *)"Firmware file in \\logic\\");
  display_set_fg_color(0x00404040);
  display_draw_horz_line(LA_INFO_Y + 62, 20, 779);

  for(i = 0; i < la_fx2_count(); i++)
  {
    d = la_fx2_get(i);
    y = LA_INFO_Y + 70 + (i * 30);

    if(d == la_dev)
    {
      display_set_fg_color(0x00103010);
      display_fill_rounded_rect(20, y - 4, 760, 26, 3);
    }

    p = la_cathex(t, d->vid, 4);
    p = la_cat(p, ":");
    la_cathex(p, d->pid, 4);
    display_set_fg_color((d == la_dev) ? GREEN_COLOR : WHITE_COLOR);
    display_text(30, y, (int8 *)t);
    display_set_fg_color(d->wide ? 0x00C080FF : 0x0060A0FF);
    display_text(130, y, (int8 *)(d->wide ? "16 ch" : "8 ch"));
    display_set_fg_color((d == la_dev) ? GREEN_COLOR : WHITE_COLOR);
    display_text(220, y, (int8 *)d->name);
    display_set_fg_color(0x00A0A0A0);
    display_text(450, y, (int8 *)d->fw);
  }

  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
  display_text(20, 412, (int8 *)"Green: connected now. The .fw files come from sigrok-firmware-fx2lafw (\\logic\\ on the card).");

  la_button(680, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);
  la_show(0, LA_INFO_Y, 800, 480 - LA_INFO_Y);

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    tp_i2c_wait_for_touch_release();

    if(y < LA_INFO_Y)
    {
      i = la_button_at(x, y);

      if(i != 0xFF)
        return(i);

      continue;
    }

    if((x >= 680) && (y >= 426))
      return(0xFF);
  }
}
#endif
#define LA_AW_Y0        (LA_INFO_Y + 70)
#define LA_AW_ROW       30
#define LA_AW_ROWS      10

LA_NOINLINE static void la_analyzers_draw(uint32 top)
{
  uint32 i, y, n = la_fx2_count();
  char   t[24], *p;
  const LA_FX2 *d;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(0x00101010);
  display_fill_rect(0, LA_INFO_Y, 799, 479 - LA_INFO_Y);
  display_set_fg_color(0x00606060);
  display_draw_rounded_rect(4, LA_INFO_Y + 2, 791, 479 - LA_INFO_Y - 4, 6);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(20, LA_INFO_Y + 10, (int8 *)"Supported analyzers (sigrok fx2lafw)");

  display_set_font(&font_2);
  display_set_fg_color(0x00808080);
  display_text(30,  LA_INFO_Y + 44, (int8 *)"VID:PID");
  display_text(130, LA_INFO_Y + 44, (int8 *)"Channels");
  display_text(220, LA_INFO_Y + 44, (int8 *)"Name");
  display_text(450, LA_INFO_Y + 44, (int8 *)"Firmware file in " LA_DIR_FW "\\");     //v1.01l1
  display_set_fg_color(0x00404040);
  display_draw_horz_line(LA_INFO_Y + 62, 20, 779);

  for(i = top; (i < n) && (i < (top + LA_AW_ROWS)); i++)
  {
    d = la_fx2_get(i);
    y = LA_AW_Y0 + ((i - top) * LA_AW_ROW);

    if(d == la_dev)
    {
      display_set_fg_color(0x00103010);
      display_fill_rounded_rect(20, y - 4, 750, 26, 3);
    }

    p = la_cathex(t, d->vid, 4);
    p = la_cat(p, ":");
    la_cathex(p, d->pid, 4);
    display_set_fg_color((d == la_dev) ? GREEN_COLOR : WHITE_COLOR);
    display_text(30, y, (int8 *)t);
    display_set_fg_color(d->wide ? 0x00C080FF : 0x0060A0FF);
    display_text(130, y, (int8 *)(d->wide ? "16 ch" : "8 ch"));
    display_set_fg_color((d == la_dev) ? GREEN_COLOR : la_fx2_is_user(d) ? YELLOW_COLOR : WHITE_COLOR);
    display_text(220, y, (int8 *)d->name);
    display_set_fg_color(0x00A0A0A0);
    display_text(450, y, (int8 *)d->fw);
  }

  //Scroll bar when the list is longer than the window
  if(n > LA_AW_ROWS)
  {
    uint32 h = LA_AW_ROWS * LA_AW_ROW, bh = (h * LA_AW_ROWS) / n, by = (h * top) / n;

    display_set_fg_color(0x00303030);
    display_fill_rect(778, LA_AW_Y0 - 4, 5, h);
    display_set_fg_color(0x00A0A0A0);
    display_fill_rect(778, LA_AW_Y0 - 4 + by, 5, bh);
  }

  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
#if 0 //v1.01l1: three short lines left of Close (they went across the screen)
  display_text(20, 396, (int8 *)"Green: connected now. Yellow: own analyzers from \\logic\\analyzers.txt (VID:PID, 8|16, file.fw, name).");
  display_text(20, 414, (int8 *)"The .fw files come from sigrok-firmware-fx2lafw (\\logic\\ on the card). Drag the list up / down.");
#endif
#if 0 //v1.01l2: Green / Yellow in their colours, the drag line centred between the left edge and Close (Dusan)
  display_text(20, 424, (int8 *)"Green: connected. Yellow: own, from " LA_DIR_FW "\\analyzers.txt");
  display_text(20, 440, (int8 *)"(VID:PID, 8|16, file.fw, name). The .fw files: sigrok-firmware-fx2lafw.");
  display_text(20, 456, (int8 *)"Drag the list up / down.");
#endif
  //v1.01l2: font_0 is 8 px per character
  display_set_fg_color(GREEN_COLOR);
  display_text(20, 424, (int8 *)"Green: connected");
  display_set_fg_color(0x00808080);
  display_text(20 + (16 * 8), 424, (int8 *)".");
  display_set_fg_color(YELLOW_COLOR);
  display_text(20 + (18 * 8), 424, (int8 *)"Yellow: own");
  display_set_fg_color(0x00808080);
  display_text(20 + (29 * 8), 424, (int8 *)", from " LA_DIR_FW "\\analyzers.txt");
  display_text(20, 440, (int8 *)"(VID:PID, 8|16, file.fw, name). The .fw files: sigrok-firmware-fx2lafw.");
  display_text(((4 + 680) / 2) - ((24 * 8) / 2), 456, (int8 *)"Drag the list up / down.");     //24 characters

  la_button(680, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);
  la_show(0, LA_INFO_Y, 800, 480 - LA_INFO_Y);
}

LA_NOINLINE static uint32 la_analyzers_window(void)
{
  uint32 x, y, i, n = la_fx2_count();
  uint32 top = 0, maxtop = (n > LA_AW_ROWS) ? (n - LA_AW_ROWS) : 0;

  la_analyzers_draw(top);
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;

    //Drag in the list: rows up / down
    if((y >= (LA_AW_Y0 - 4)) && (y < (LA_AW_Y0 + (LA_AW_ROWS * LA_AW_ROW))) && maxtop)
    {
      int32 y0 = y, t0 = top, tn;

      while(havetouch)
      {
        tn = t0 - (((int32)ytouch - y0) / LA_AW_ROW);

        if(tn < 0)
          tn = 0;

        if(tn > (int32)maxtop)
          tn = maxtop;

        if((uint32)tn != top)
        {
          top = tn;
          la_analyzers_draw(top);
        }

        tp_i2c_read_status();
      }

      continue;
    }

    tp_i2c_wait_for_touch_release();

    if(y < LA_INFO_Y)
    {
      i = la_button_at(x, y);

      if(i != 0xFF)
        return(i);

      continue;
    }

    if((x >= 680) && (y >= 426))
      return(0xFF);
  }
}

LA_NOINLINE static void la_file_draw(void)
{
  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(0x00101010);
  display_fill_rect(0, LA_INFO_Y, 799, 479 - LA_INFO_Y);
  display_set_fg_color(0x00606060);
  display_draw_rect(4, LA_INFO_Y + 2, 791, 479 - LA_INFO_Y - 4);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(20, LA_INFO_Y + 10, (int8 *)"More");     //v1.01k8: was File

  la_button(40, 110, 220, 60, "Save .sr", la_got_bytes ? 0x00006000 : 0x00303030, la_got_bytes ? WHITE_COLOR : 0x00606060);
  la_button(290, 110, 220, 60, "Load .sr", 0x00303030, WHITE_COLOR);
  la_button(540, 110, 220, 60, "Speed test", 0x00704000, WHITE_COLOR);
  la_button(540, 300, 220, 50, "Show the log", 0x00303030, WHITE_COLOR);     //v1.01j6: the List has no Log button now

  display_set_font(&font_0);
  display_set_fg_color(0x00A0A0A0);
#if 0 //v1.01j5: 4 px more between the lines
  display_text(40, 200, (int8 *)"Save: the record as \\logic_rec\\la_NNN.sr (opens in PulseView with all sigrok decoders).");
  display_text(40, 218, (int8 *)"Load: the .sr files saved by the scope (PulseView files are compressed).");
  display_text(40, 236, (int8 *)"Speed test: captures at rising rates, the result in the log.");
#endif
#if 0 //v1.01l1: \\logic_analyzer_rec
  display_text(40, 200, (int8 *)"Save: the record as \\logic_rec\\la_NNN.sr (opens in PulseView with all sigrok decoders).");
#endif
  display_text(40, 200, (int8 *)"Save: the record as " LA_DIR_REC "\\la_NNN.sr (PulseView opens it).");
  display_text(40, 222, (int8 *)"Load: the .sr files saved by the scope (PulseView files are compressed).");
  display_text(40, 244, (int8 *)"Speed test: captures at rising rates, the result in the log.");

#if 0 //v1.01l0: under the title (Dusan)
  display_set_fg_color(la_result_color);
  display_text(40, 280, (int8 *)la_result);
#endif
  display_set_font(&font_0);
  display_set_fg_color(la_result_color);
  display_text(20, LA_INFO_Y + 34, (int8 *)la_result);

  //v1.01l0: Auto save .sr after every record
  la_button(290, 300, 220, 50, la_autosave ? "Auto save .sr: On" : "Auto save .sr: Off", la_autosave ? 0x00006000 : 0x00303030, WHITE_COLOR);
  display_set_font(&font_0);
  display_set_fg_color(0x00A0A0A0);
#if 0 //v1.01l3: next to Close in two lines (Dusan)
  display_text(40, 370, (int8 *)"Auto save: every record (Repeat: every trigger) as " LA_DIR_REC "\\la_NNN.sr.");     //v1.01l1
#endif
  display_text(20, 436, (int8 *)"Auto save: every record (Repeat: every trigger)");     //v1.01l3
  display_text(20, 452, (int8 *)"as " LA_DIR_REC "\\la_NNN.sr.");

#if 0 //v1.01k8: in its own window (Analyzers button)
  //v1.01k7: the supported analyzers (VID:PID, channels, name), the connected one green (Dusan)
  {
    uint32 i;
    char   t[64], *p;
    const LA_FX2 *d;

    display_set_fg_color(WHITE_COLOR);
    display_text(40, 304, (int8 *)"Supported analyzers (fx2lafw):");

    for(i = 0; i < la_fx2_count(); i++)
    {
      d = la_fx2_get(i);
      p = la_cathex(t, d->vid, 4);
      p = la_cat(p, ":");
      p = la_cathex(p, d->pid, 4);
      p = la_cat(p, d->wide ? "  16 ch  " : "   8 ch  ");
      la_cat(p, d->name);
      display_set_fg_color((d == la_dev) ? GREEN_COLOR : 0x00A0A0A0);
      display_text(40, 322 + (i * 16), (int8 *)t);
    }
  }
#endif
#if 0 //v1.01k9: "Supported analyzers", at the left (Dusan)
  la_button(290, 300, 220, 50, "Analyzers", 0x00203C70, WHITE_COLOR);     //v1.01k8: the supported analyzers
#endif
  la_button(40, 300, 220, 50, "Supported analyzers", 0x00203C70, WHITE_COLOR);

  la_button(680, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);
  la_show(0, LA_INFO_Y, 800, 480 - LA_INFO_Y);
}

LA_NOINLINE static uint32 la_file_window(void)
{
  uint32 x, y, next = 0xFF;
  int32  r;
  char   name[24], t[80];

  la_file_draw();
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    tp_i2c_wait_for_touch_release();

    if(y < LA_INFO_Y)
    {
      next = la_button_at(x, y);

      if(next != 0xFF)
        break;

      continue;
    }

    if((x >= 680) && (y >= 426))
      break;

    //v1.01l0: Auto save on / off
    if((x >= 290) && (x < 510) && (y >= 300) && (y < 350))
    {
      la_autosave ^= 1;
      la_settings_save();
      la_file_draw();
      continue;
    }

    //v1.01k8: the supported analyzers (k9: at the left)
    if((x >= 40) && (x < 260) && (y >= 300) && (y < 350))
    {
      next = la_analyzers_window();

      if(next != 0xFF)
        break;

      la_file_draw();
      continue;
    }

    //v1.01j6: Show the log
    if((x >= 540) && (x < 760) && (y >= 300) && (y < 350))
    {
      la_view = LA_VIEW_LOG;
      la_log_back = 0;
      la_log_left = 0;
      break;
    }

    if((y < 110) || (y > 170))
      continue;

    //Save
    if((x >= 40) && (x < 260) && la_got_bytes)
    {
      name[0] = 0;

      if(la_sr_save(name))
      {
        la_cat(la_cat(la_cat(t, "Saved " LA_DIR_REC "\\"), name), "");     //v1.01l1
        la_set_result(t, GREEN_COLOR);
      }
      else if(la_result_color != RED_COLOR)
        la_set_result("Save failed (see the log)", RED_COLOR);

      la_file_draw();
    }
    //Load
    else if((x >= 290) && (x < 510))
    {
      la_nfiles = la_sr_list(la_files, 32);

      if(!la_nfiles)
      {
        la_set_result("No .sr files in " LA_DIR_REC, ORANGE_COLOR);     //v1.01l1
        la_file_draw();
        continue;
      }

      r = la_pick2("Load a record (" LA_DIR_REC ", newest first)", la_nfiles, 4, 0xFFFF, 0, la_file_text);

      if((r >= 0) && ((uint32)r < la_nfiles))
      {
        if(la_sr_load(la_files[r]))
        {
          la_after_load();
          la_cat(la_cat(t, "Loaded "), la_files[r]);
          la_set_result(t, GREEN_COLOR);
          break;
        }
      }
      else if(r >= LA_PICK_BTN)
      {
        next = r - LA_PICK_BTN;
        break;
      }

      la_file_draw();
    }
    //Speed test
    else if((x >= 540) && (x < 760))
    {
      //v1.01k7: the log at once, every step shows there (Dusan)
      la_view     = LA_VIEW_LOG;
      la_log_back = 0;
      la_log_left = 0;
      la_draw_all();
      la_do_speed_test();
      break;
    }
  }

  return(next);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Touch

//Scroll box: redrawn only when the window moves by a pixel of the box, the text after the touch
LA_NOINLINE static void la_bar_drag(void)
{
  uint32 total = la_samples();
  uint32 shown, wx, ww;
  int32  grab, first, max_first, px, last_px = -1;

  if(!total || (la_view != LA_VIEW_TRACES))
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
    px = (int32)xtouch - grab - 4;

    if(px != last_px)
    {
      last_px = px;
      first = (int32)(((int64)px * total) / LA_BAR_IN);

      if(first < 0)
        first = 0;

      if(first > max_first)
        first = max_first;

      if((uint32)first != la_first)
      {
        la_first = (uint32)first;
        la_redraw_scroll();
      }
    }

    tp_i2c_read_status();
  }

  la_redraw_text();
}

//Dragging the traces left / right
LA_NOINLINE static void la_trace_drag(void)
{
  int32 x0 = xtouch, dx, last_dx = 0, first0 = (int32)la_first, f;

  if((la_view != LA_VIEW_TRACES) || !la_got_bytes)
  {
    tp_i2c_wait_for_touch_release();
    return;
  }

  while(havetouch)
  {
    dx = (int32)xtouch - x0;

    if(dx != last_dx)
    {
      last_dx = dx;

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
        la_redraw_scroll();
      }
    }

    tp_i2c_read_status();
  }

  la_redraw_text();
}

//v1.01j2: touch on the traces: a drag near a cursor moves it, another drag moves the traces, a tap sets cursor A, then B,
//then moves the nearer one (the channel row tapped becomes the measurement channel), a long press (0.8 s) clears them
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01k5: channel window (from Inputs and a long press on a label in the traces): colour, name, hidden. Kept per analyzer
//(8 channel / 16 channel set) in sector 713.

#define LA_CW_COL_Y     96
#define LA_CW_NAME_Y    210
#define LA_CW_HIDE_Y    266
#define LA_CW_NEXT_Y    322
#define LA_CW_X         130

LA_NOINLINE static void la_chan_draw(uint32 ch)
{
  uint32 set = la_set_now();
  uint32 i, x, y, c = la_ch_col[set][ch] % LA_COLORS;
  char   t[48], *p;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(0x00101010);
  display_fill_rect(0, LA_INFO_Y, 799, 479 - LA_INFO_Y);
  display_set_fg_color(0x00606060);
  display_draw_rounded_rect(4, LA_INFO_Y + 2, 791, 479 - LA_INFO_Y - 4, 6);

  //Title: the channel, the set
  la_ch_fullname(ch, t);
  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(20, LA_INFO_Y + 10, (int8 *)"Channel");
  la_ch_label(110, LA_INFO_Y + 10, ch, t);

  display_set_font(&font_0);
  display_set_fg_color(0x00A0A0A0);
  p = la_cat(t, set ? "16 channel analyzer" : "8 channel analyzer");

  if(la_dev)
  {
    p = la_cat(p, " ");
    p = la_cathex(p, la_dev->vid, 4);
    p = la_cat(p, ":");
    p = la_cathex(p, la_dev->pid, 4);
  }

  display_text(790 - (la_len(t) * 8), LA_INFO_Y + 14, (int8 *)t);

  //Colours: 6 + 5, the chosen one framed
  display_set_font(&font_3);
  display_set_fg_color(0x00A0A0A0);
  display_text(20, LA_CW_COL_Y + 12, (int8 *)"Colour");

  for(i = 0; i < LA_COLORS; i++)
  {
    x = LA_CW_X + ((i % 6) * 110);
    y = LA_CW_COL_Y + ((i / 6) * 52);

    la_button(x, y, 100, 40, la_color_names[i], (i == LA_COL_BLACK) ? BLACK_COLOR : la_palette[i], la_on_color(i));

    if(i == LA_COL_BLACK)
    {
      display_set_fg_color(0x00C8C8C8);
      display_draw_rounded_rect(x, y, 100, 40, 3);
    }

    if(i == c)
    {
      display_set_fg_color(WHITE_COLOR);
      display_draw_rounded_rect(x - 3, y - 3, 106, 46, 4);
      display_draw_rounded_rect(x - 4, y - 4, 108, 48, 5);
    }
  }

  //Name
  display_set_font(&font_3);
  display_set_fg_color(0x00A0A0A0);
  display_text(20, LA_CW_NAME_Y + 12, (int8 *)"Name");
  la_button(LA_CW_X, LA_CW_NAME_Y, 300, 40, la_ch_uname[set][ch][0] ? la_ch_uname[set][ch] : "(none: CHn)", 0x00303030,
            la_ch_uname[set][ch][0] ? WHITE_COLOR : 0x00808080);
  la_button(LA_CW_X + 320, LA_CW_NAME_Y, 100, 40, "Clear", 0x00303030, WHITE_COLOR);

  //Hidden
  display_set_fg_color(0x00A0A0A0);
  display_text(20, LA_CW_HIDE_Y + 12, (int8 *)"Traces");
  la_button(LA_CW_X, LA_CW_HIDE_Y, 140, 40, "Shown", la_ch_hide[set][ch] ? 0x00303030 : 0x00006000, WHITE_COLOR);
  la_button(LA_CW_X + 160, LA_CW_HIDE_Y, 140, 40, "Hidden", la_ch_hide[set][ch] ? 0x00704000 : 0x00303030, WHITE_COLOR);

  //Previous / next channel
  display_set_fg_color(0x00A0A0A0);
  display_text(20, LA_CW_NEXT_Y + 12, (int8 *)"Channel");
  la_button(LA_CW_X, LA_CW_NEXT_Y, 140, 40, "< previous", 0x00303030, WHITE_COLOR);
  la_button(LA_CW_X + 160, LA_CW_NEXT_Y, 140, 40, "next >", 0x00303030, WHITE_COLOR);

  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
  display_text(20, 384, (int8 *)"Pick the colour of the wire: the trace takes it. Black is drawn dark grey with a light label.");
  display_text(20, 402, (int8 *)"The name shows in the traces and in a saved .sr (PulseView); a decoder signal (SDA ..) goes first.");
  display_text(20, 420, (int8 *)"Kept separately for the 8 channel and the 16 channel analyzer.");

  la_button(680, 430, 100, 38, "Close", 0x00505050, WHITE_COLOR);

  la_show(0, LA_INFO_Y, 800, 480 - LA_INFO_Y);
}

LA_NOINLINE static void la_chan_window(uint32 ch)
{
  uint32 set = la_set_now();
  uint32 n   = la_dev_channels();
  uint32 x, y, i;

  if(ch >= n)
    return;

  la_chan_draw(ch);
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    y = ytouch;
    tp_i2c_wait_for_touch_release();

    //Close, or a tap on the buttons at the top
    if(((x >= 680) && (y >= 426)) || (y < LA_INFO_Y))
      break;

    if(x < LA_CW_X)
      continue;

    i = x - LA_CW_X;

    if((y >= LA_CW_COL_Y) && (y < (LA_CW_COL_Y + 92)))
    {
      i = ((i / 110) < 6) ? ((i / 110) + (((y - LA_CW_COL_Y) / 52) * 6)) : 99;

      if(i < LA_COLORS)
        la_ch_col[set][ch] = i;
    }
    else if((y >= LA_CW_NAME_Y) && (y < (LA_CW_NAME_Y + 40)))
    {
      if(i < 300)
      {
        char nm[LA_CHN_LEN + 1], ttl[32], *q;
        uint32 k;

        for(k = 0; k <= LA_CHN_LEN; k++)
          nm[k] = la_ch_uname[set][ch][k];

        q = la_cat(ttl, "Name of D");
        la_catu(q, ch);
        scope_kb_allow_empty = 1;

        if(scope_text_keyboard(ttl, nm, LA_CHN_LEN))
        {
          for(k = 0; (k < LA_CHN_LEN) && nm[k]; k++)
            la_ch_uname[set][ch][k] = ((nm[k] >= 32) && (nm[k] <= 126) && (nm[k] != '=')) ? nm[k] : '_';

          la_ch_uname[set][ch][k] = 0;
        }

        scope_kb_allow_empty = 0;

        //The keyboard used the whole screen
        display_set_screen_buffer(displaybuffertmp);
        la_draw_buttons(0xFF);
        la_show(0, 0, 800, LA_INFO_Y);
      }
      else if((i >= 320) && (i < 420))
        la_ch_uname[set][ch][0] = 0;
    }
    else if((y >= LA_CW_HIDE_Y) && (y < (LA_CW_HIDE_Y + 40)))
    {
      if(i < 140)
        la_ch_hide[set][ch] = 0;
      else if((i >= 160) && (i < 300))
        la_ch_hide[set][ch] = 1;
    }
    else if((y >= LA_CW_NEXT_Y) && (y < (LA_CW_NEXT_Y + 40)))
    {
      if(i < 140)
        ch = ch ? (ch - 1) : (n - 1);
      else if((i >= 160) && (i < 300))
        ch = ((ch + 1) < n) ? (ch + 1) : 0;
    }

    la_chan_draw(ch);
  }

  la_settings_save();
}

LA_NOINLINE static void la_trace_touch(void)
{
  uint32 x0 = xtouch, y0 = ytouch, t0 = timer0_get_ticks(), i, nch;
  int32  xa = la_sample_x(la_cur_a), xb = la_sample_x(la_cur_b), dx;
  uint32 *cur = 0;

  if((la_view != LA_VIEW_TRACES) || !la_got_bytes)
  {
    tp_i2c_wait_for_touch_release();
    return;
  }

  //Grab a cursor
  if((xa >= 0) && (((int32)x0 - xa) <= 8) && ((xa - (int32)x0) <= 8))
    cur = &la_cur_a;
  else if((xb >= 0) && (((int32)x0 - xb) <= 8) && ((xb - (int32)x0) <= 8))
    cur = &la_cur_b;

  if(cur)
  {
    while(havetouch)
    {
      i = la_x_sample(xtouch);

      if(i != *cur)
      {
        *cur = i;
        la_redraw_scroll();
      }

      tp_i2c_read_status();
    }

    la_redraw_text();
    return;
  }

  //A drag or a tap
  while(havetouch)
  {
    dx = (int32)xtouch - (int32)x0;

    if((dx > 4) || (dx < -4))
    {
      la_trace_drag();
      return;
    }

    //Long press: cursors off
    if((timer0_get_ticks() - t0) > 800)
    {
      //v1.01k5: on a channel label: the channel window (colour, name, hide)
      if(x0 < LA_TRACE_X)
      {
        nch = la_rows_make();
        i   = (y0 >= LA_AREA_Y) ? ((y0 - LA_AREA_Y) / (LA_AREA_H / nch)) : 99;
#if 0 //v1.01k6: at once after the time, the window waits for the release itself (Dusan)
        tp_i2c_wait_for_touch_release();
#endif

        if(i < nch)
          la_chan_window(la_row_ch[i]);

        la_draw_all();
        return;
      }

      la_cur_a = LA_NO_TRIG;
      la_cur_b = LA_NO_TRIG;
      tp_i2c_wait_for_touch_release();
      la_redraw_scroll();
      la_redraw_text();
      return;
    }

    tp_i2c_read_status();
  }

  //Tap: the channel of the row, a cursor
#if 0 //v1.01k5: rows without the hidden channels
  nch = la_disp_channels();

  if(y0 >= LA_AREA_Y)
  {
    i = (y0 - LA_AREA_Y) / (LA_AREA_H / nch);

    if(i < nch)
      la_meas_ch = i;
  }
#endif
  nch = la_rows_make();

  if(y0 >= LA_AREA_Y)
  {
    i = (y0 - LA_AREA_Y) / (LA_AREA_H / nch);

    if(i < nch)
      la_meas_ch = la_row_ch[i];
  }

  if(x0 < LA_TRACE_X)
  {
    la_redraw_scroll();
    la_redraw_text();
    return;
  }

  i = la_x_sample(x0);

  if(la_cur_a == LA_NO_TRIG)
    la_cur_a = i;
  else if(la_cur_b == LA_NO_TRIG)
    la_cur_b = i;
  else
  {
    uint32 da = (i > la_cur_a) ? (i - la_cur_a) : (la_cur_a - i);
    uint32 db = (i > la_cur_b) ? (i - la_cur_b) : (la_cur_b - i);

    if(da <= db)
      la_cur_a = i;
    else
      la_cur_b = i;
  }

  la_redraw_scroll();
  la_redraw_text();
}

//v1.01j3: table touch
LA_NOINLINE static void la_table_touch(void)
{
  int32  y0 = ytouch, dy, last = 0, f0 = (int32)la_tab_first, f;
  uint32 moved = 0, row;

  while(havetouch)
  {
    dy = (int32)ytouch - y0;

    if((dy > 6) || (dy < -6))
      moved = 1;

    if(moved && ((dy / 16) != last))
    {
      last = dy / 16;
      f = f0 - last;

      if(f < 0)
        f = 0;

      if((uint32)f >= la_nev)
        f = la_nev ? (la_nev - 1) : 0;

      la_tab_first = f;
      display_set_screen_buffer(displaybuffertmp);
      la_draw_table();
      la_show(0, LA_AREA_Y, 800, LA_AREA_H + 1);
    }

    tp_i2c_read_status();
  }

  if(moved || (y0 < (LA_AREA_Y + 20)))
    return;

  //Tap on a row: that event in the middle of the traces, cursor A on it
  row = la_tab_first + ((y0 - (LA_AREA_Y + 20)) / 16);

  if(row < la_nev)
  {
    la_cur_a = la_ev[row].s;
    la_first = (la_ev[row].s > (la_shown() / 2)) ? (la_ev[row].s - (la_shown() / 2)) : 0;
    la_limit_first();
    la_view = LA_VIEW_TRACES;
    la_draw_all();
  }
}

static void la_zoom_step(int32 step)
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
  uint32 b, redraw;
  int32  r;

  la_page_start();
  la_fix_settings();

  la_show_n = 0;     //v1.01k9: Shown is gone (Trace in Inputs), a saved value hides nothing

#if 0 //v1.01k6: the traces at the start, the log only after an error (Dusan: no log when all went well)
  if(la_view == LA_VIEW_INPUTS)
    la_view = LA_VIEW_LOG;
#endif
  la_view = LA_VIEW_TRACES;

  la_log_seq = glog_get_seq();
  la_draw_all();

  while(1)
  {
    usb_host_poll();
    glog_tick();

    redraw = la_device_poll();

    //v1.01k6: an error while connecting (or a USB error): the log at once
    {
      static uint32 last_state = 0xFF;
      uint32 st = usb_host_state();

      if(((redraw && (la_result_color == RED_COLOR)) || ((st != last_state) && (st == UH_STATE_ERROR))) &&
         (la_view == LA_VIEW_TRACES))
      {
        la_view = LA_VIEW_LOG;
        redraw  = 1;
      }

      last_state = st;
    }

    //Inputs view: a short capture every 200 ms; stopped after an error
    if(la_view == LA_VIEW_INPUTS)
    {
      if(la_inp_stop)
      {
        la_inp_stop = 0;
        la_view = LA_VIEW_LOG;

        if(la_result_color != RED_COLOR)
          la_set_result("Inputs stopped (see the log)", RED_COLOR);

        redraw = 1;
      }
      else if((timer0_get_ticks() - la_inp_tick) >= 200)
      {
        la_inp_tick = timer0_get_ticks();
        la_inputs_capture();

        if(!la_inp_stop)
        {
          display_set_screen_buffer(displaybuffertmp);
          la_draw_inputs();
          la_show(0, LA_AREA_Y, 800, LA_INP_H + 1);     //v1.01k6: the window down to the bottom
        }
      }
    }

    if(redraw)
    {
      la_log_seq = glog_get_seq();
      la_draw_all();
    }
    else if((la_view == LA_VIEW_LOG) && (glog_get_seq() != la_log_seq))
    {
      //v1.01k7: moved back: the same lines stay (back + the new ones), else the newest at the bottom
      if(la_log_back)
        la_log_back += glog_get_seq() - la_log_seq;

      la_log_seq = glog_get_seq();
      display_set_screen_buffer(displaybuffertmp);
      la_draw_log();
      la_show(0, LA_AREA_Y, 800, LA_LOGW_H + 1);     //v1.01k7: down to the bottom
    }

    tp_i2c_read_status();

    if(!havetouch)
      continue;

    b = la_button_at(xtouch, ytouch);

#if 0 //v1.01j2: Trigger, lists that close on a top button (that button runs next), 8/16 ch in the rate list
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
        case LA_B_DECODER:
          la_decoder_window();
          break;

        case LA_B_RATE:
          r = la_pick("Sample rate", LA_RATES, 4, la_rate_i, la_wide ? (LA_RATE_12M + 1) : LA_RATES, la_rate_text);

          if(r >= 0)
            la_rate_i = r;
          break;

        case LA_B_SIZE:
        {
          uint32 off = LA_SIZES;

          while(off && (la_size_bytes(off - 1) > la_buf_size))
            off--;

          r = la_pick("Record length (time at the chosen rate)", LA_SIZES, 3, la_size_i, off, la_size_text);

          if(r >= 0)
            la_size_i = r;
          break;
        }

        case LA_B_CH:
          if(la_dev && la_dev->wide)
          {
            la_wide ^= 1;
            la_fix_settings();
          }
          break;

        case LA_B_INPUTS:
          la_view = (la_view == LA_VIEW_INPUTS) ? LA_VIEW_LOG : LA_VIEW_INPUTS;
          la_inp_tick = 0;
          la_inp_ok   = 0;
          la_inp_stop = 0;
          break;

        case LA_B_CAPTURE:
          la_do_capture();
          break;

        case LA_B_SPEED:
          la_do_speed_test();
          break;

        case LA_B_VIEW:
          la_view = (la_view == LA_VIEW_TRACES) ? LA_VIEW_LOG : LA_VIEW_TRACES;
          break;
      }

      la_log_seq = glog_get_seq();
      la_draw_all();
      continue;
    }

#endif
    //v1.01j2: a list closed by a button at the top hands that button on (next)
    if(b != 0xFF)
    {
      uint32 next, closing = 0;

      //Pressed look until released
      display_set_screen_buffer(displaybuffertmp);
      la_draw_buttons(b);
      la_show(0, 0, 800, 42);
      tp_i2c_wait_for_touch_release();

      while(b != 0xFF)
      {
        next = 0xFF;

        if(b == LA_B_CLOSE)
        {
          closing = 1;
          break;
        }

        switch(b)
        {
          case LA_B_DECODER:
            next = la_decoder_window();     //v1.01j4: a tapped button at the top comes back
            break;

          case LA_B_TRIGGER:
            next = la_trigger_window();
            break;

          case LA_B_RATE:
#if 0 //v1.01k7: 8 / 16 ch and Shown keep the list open, a rate closes it; Close at the left
            la_pick_cur2 = LA_RATES + la_wide;     //v1.01j3
            la_pick_cur2_fill = la_wide ? 0x00602080 : 0x00104890;     //v1.01j4: 16 ch purple, 8 ch blue
            r = la_pick2("Sample rate and channels", LA_RATES + 3, 4, la_rate_i, la_rate_ok, la_rate_text);
            la_pick_cur2 = 0xFFFF;

            if((r >= 0) && (r < LA_RATES))
              la_rate_i = r;
            else if(r == (LA_RATES + 2))
            {
              int32 c = la_pick2("Shown channels (D0 up)", 17, 6, la_show_n, 0, la_shown_text);

              if((c >= 0) && (c < 17))
                la_show_n = c;
              else if(c >= LA_PICK_BTN)
                next = c - LA_PICK_BTN;
            }
            else if((r >= LA_RATES) && (r < (LA_RATES + 2)))
            {
              la_wide = r - LA_RATES;
              la_fix_settings();
            }
            else if(r >= LA_PICK_BTN)
              next = r - LA_PICK_BTN;
#endif
            {
            uint32 old_rate = la_rate_i, old_wide = la_wide, old_size = la_size_i;     //v1.01l5: for Cancel

            while(1)
            {
              la_pick_cur2 = LA_RATES + la_wide;     //v1.01j3
              la_pick_cur2_fill = la_wide ? 0x00602080 : 0x00104890;     //v1.01j4: 16 ch purple, 8 ch blue
#if 0 //v1.01l5: Cancel at the left, Close at the right
              la_pick_close = 1;
#endif
              la_pick_cc = 1;     //v1.01l5
#if 0 //v1.01k9: without Shown (the Trace boxes in Inputs do it per channel, Dusan)
              r = la_pick2("Sample rate and channels", LA_RATES + 3, 4, la_rate_i, la_rate_ok, la_rate_text);
#endif
              r = la_pick2("Sample rate and channels", LA_RATES + 2, 4, la_rate_i, la_rate_ok, la_rate_text);
#if 0 //v1.01l5
              la_pick_close = 0;
#endif
              la_pick_cc = 0;     //v1.01l5
              la_pick_cur2 = 0xFFFF;

              //v1.01l5: Cancel: the rate, the channels (8 / 16 ch keeps the list open) and the length from before
              if(r == LA_PICK_CANCEL)
              {
                la_rate_i = old_rate;
                la_wide   = old_wide;
                la_size_i = old_size;
                la_fix_settings();
                break;
              }

              if((r >= 0) && (r < LA_RATES))
                la_rate_i = r;
              else if(r == (LA_RATES + 2))
              {
                int32 c = la_pick2("Shown channels (D0 up)", 17, 6, la_show_n, 0, la_shown_text);

                if((c >= 0) && (c < 17))
                  la_show_n = c;
                else if(c >= LA_PICK_BTN)
                {
                  next = c - LA_PICK_BTN;
                  break;
                }

                continue;
              }
              else if((r >= LA_RATES) && (r < (LA_RATES + 2)))
              {
                la_wide = r - LA_RATES;
                la_fix_settings();
                la_top_buttons();     //the button shows the channels at once
                continue;
              }
              else if(r >= LA_PICK_BTN)
                next = r - LA_PICK_BTN;

              break;
            }
            }     //v1.01l5
            break;

          case LA_B_SIZE:
          {
            char t[60], *p;

            p = la_cat(t, "Record length at ");
            p = la_cat_rate(p, la_rates[la_rate_i]);
            p = la_cat(p, ", ");
            p = la_catu(p, la_wide ? 16 : 8);
            la_cat(p, " channels");

            la_pick_cur_fill = 0x00004848;     //v1.01j5: Record length teal
            la_pick_cc = 1;     //v1.01l5: Cancel left, Close right (nothing changes before an item is tapped)
            r = la_pick2(t, LA_SIZES, 3, la_size_i, la_size_ok, la_size_text);
            la_pick_cc = 0;
            la_pick_cur_fill = 0x00006000;

            if((r >= 0) && (r < LA_SIZES))
              la_size_i = r;
            else if(r >= LA_PICK_BTN)
              next = r - LA_PICK_BTN;
            break;
          }

          case LA_B_INPUTS:
#if 0 //v1.01k7: a button for each view
            la_view = (la_view == LA_VIEW_INPUTS) ? LA_VIEW_LOG : LA_VIEW_INPUTS;
#endif
            la_view = LA_VIEW_INPUTS;
            la_inp_tick = 0;
            la_inp_ok   = 0;
            la_inp_stop = 0;
            break;

          //v1.01k7: Traces, Table
          case LA_B_TRACES:
            la_view = LA_VIEW_TRACES;
            break;

          case LA_B_TABLE:
            if(la_view == LA_VIEW_INPUTS)
              la_view = LA_VIEW_TRACES;

            next = la_table_window();
            break;

          case LA_B_CAPTURE:
            la_do_capture();
            break;

          //v1.01j4: File (Save, Load, Speed test)
          case LA_B_FILE:
            next = la_file_window();
            break;

#if 0 //v1.01k7: no view button
          case LA_B_VIEW:
#endif
#if 0 //v1.01j3: Traces -> Table -> Log -> Traces
            la_view = (la_view == LA_VIEW_TRACES) ? LA_VIEW_LOG : LA_VIEW_TRACES;
#endif
#if 0 //v1.01j5: the table is a full screen window as the scope's List (Log and Traces from its panel)
            if(la_view == LA_VIEW_TRACES)
            {
              la_view = LA_VIEW_TABLE;
              la_tab_first = la_ev_find(la_first);     //the table at the shown part
            }
            else
              la_view = (la_view == LA_VIEW_TABLE) ? LA_VIEW_LOG : LA_VIEW_TRACES;
#endif
#if 0 //v1.01k7: a Traces and a Table button
            if(la_view == LA_VIEW_TRACES)
              next = la_table_window();
            else
              la_view = LA_VIEW_TRACES;
#endif
            break;
        }

        b = next;

        //The next button: its pressed look for a moment (no touch to wait for)
        if(b != 0xFF)
        {
          display_set_screen_buffer(displaybuffertmp);
          la_draw_buttons(b);
          la_show(0, 0, 800, 42);
        }
      }

      if(closing)
      {
        //v1.01l0: at once a sign (the settings, the log and the USB host take a moment)
        display_set_screen_buffer(displaybuffertmp);
        display_set_fg_color(0x00202020);
        display_fill_rounded_rect(240, 200, 320, 80, 8);
        display_set_fg_color(YELLOW_COLOR);
        display_draw_rounded_rect(240, 200, 320, 80, 8);
        display_set_font(&font_3);
        display_text(400 - (la_text_w("Closing the logic analyzer ...") / 2), 232, (int8 *)"Closing the logic analyzer ...");
        la_show(240, 200, 322, 82);
        break;
      }

      la_settings_save();
      la_log_seq = glog_get_seq();
      la_draw_all();
      continue;
    }

    //v1.01k7: a tap on the result line (line 1): the log
    if((ytouch >= LA_RES_Y) && (ytouch < (LA_RES_Y + LA_INFO_H)))
    {
      tp_i2c_wait_for_touch_release();
      la_view     = LA_VIEW_LOG;
      la_log_back = 0;
      la_log_left = 0;
      la_log_seq  = glog_get_seq();
      la_draw_all();
      continue;
    }

    //Scroll box (v1.01k6: not in Inputs, k7: not in the log)
    if((la_view != LA_VIEW_INPUTS) && (la_view != LA_VIEW_LOG) && (ytouch >= (LA_BAR_Y - 4)) && (xtouch <= (LA_BAR_X + LA_BAR_W)))
    {
      la_bar_drag();
      continue;
    }

    //Zoom (v1.01k6: not in Inputs, k7: not in the log)
    if((la_view != LA_VIEW_INPUTS) && (la_view != LA_VIEW_LOG) && (ytouch >= (LA_ZOOM_Y - 4)))
    {
#if 0 //v1.01l3: - T +
      if((xtouch >= LA_ZOUT_X) && (xtouch < (LA_ZOUT_X + LA_ZOOM_W + 3)))
        la_zoom_step(1);
      else if(xtouch >= LA_ZIN_X)
        la_zoom_step(-1);
      else if((xtouch >= (LA_TJ_X - 3)) && (xtouch < LA_ZOUT_X))
        la_view_to_trig();     //v1.01l2: T
#endif
      if((xtouch >= (LA_ZOUT_X - 3)) && (xtouch < (LA_TJ_X - 1)))
        la_zoom_step(1);
      else if((xtouch >= (LA_TJ_X - 1)) && (xtouch < (LA_ZIN_X - 1)))
        la_view_to_trig();     //v1.01l3: T
      else if(xtouch >= (LA_ZIN_X - 1))
        la_zoom_step(-1);

      if(la_view == LA_VIEW_TRACES)
      {
        la_redraw_scroll();
        la_redraw_text();
      }

      tp_i2c_wait_for_touch_release();
      continue;
    }

    //v1.01j6: log: drag up / down (older / newer lines) and left / right (long lines)
#if 0 //v1.01k7: the window down to the bottom
    if((la_view == LA_VIEW_LOG) && (ytouch >= LA_AREA_Y) && (ytouch < (LA_AREA_Y + LA_AREA_H)))
#endif
    //v1.01k8: All / Short and Clear in the head of the log
    if((la_view == LA_VIEW_LOG) && (ytouch >= LA_AREA_Y) && (ytouch < (LA_AREA_Y + LA_LOGW_HEAD)) && (xtouch >= LA_LOGW_BX))
    {
      uint32 bx = xtouch;

      tp_i2c_wait_for_touch_release();

      if(bx < (LA_LOGW_BX + 56))     //v1.01k9: 54 px buttons
        la_log_short ^= 1;
      else
        glog_clear_window();

      la_log_back = 0;
      la_log_left = 0;
      la_log_seq  = glog_get_seq();
      display_set_screen_buffer(displaybuffertmp);
      la_draw_log();
      la_show(0, LA_AREA_Y, 800, LA_LOGW_H + 1);
      continue;
    }

    if((la_view == LA_VIEW_LOG) && (ytouch >= LA_AREA_Y))
    {
      int32 x0 = xtouch, y0 = ytouch, b0 = (int32)la_log_back, l0 = (int32)la_log_left, nb, nlft;

      while(havetouch)
      {
        nb   = b0 + (((int32)ytouch - y0) / 16);
        nlft = l0 - (((int32)xtouch - x0) / 8);

        if(nb < 0)   nb = 0;
#if 0 //v1.01k7: up to the oldest line
        if(nb > 190) nb = 190;
#endif
        if(nb > (int32)la_log_maxback) nb = la_log_maxback;
        if(nlft < 0) nlft = 0;
#if 0 //v1.01k5: only up to the end of the longest shown line (Dusan: went far past the text)
        if(nlft > 150) nlft = 150;
#endif
        if(nlft > (int32)la_log_maxleft) nlft = la_log_maxleft;

        if(((uint32)nb != la_log_back) || ((uint32)nlft != la_log_left))
        {
          la_log_back = nb;
          la_log_left = nlft;
          display_set_screen_buffer(displaybuffertmp);
          la_draw_log();
          la_show(0, LA_AREA_Y, 800, LA_LOGW_H + 1);     //v1.01k7
        }

        tp_i2c_read_status();
      }

      continue;
    }

    //v1.01j3: table: drag up / down scrolls, a tap shows the event in the traces
    if((la_view == LA_VIEW_TABLE) && (ytouch >= LA_AREA_Y) && (ytouch < (LA_AREA_Y + LA_AREA_H)))
    {
      la_table_touch();
      continue;
    }

#if 0 //v1.01k6: rows of the Inputs window, the Trace box
    //v1.01k5: Inputs: a tap on a channel opens its window (colour, name, hide)
    if((la_view == LA_VIEW_INPUTS) && (ytouch >= LA_AREA_Y) && (ytouch < (LA_AREA_Y + LA_AREA_H)))
    {
      uint32 rw = (ytouch >= (LA_AREA_Y + 4)) ? ((ytouch - LA_AREA_Y - 4) / 42) : 99;
      uint32 ch = ((xtouch >= 404) ? 8 : 0) + rw;

      tp_i2c_wait_for_touch_release();

      if(la_inp_ok && (rw < 8) && (ch < (la_inp_wide ? 16 : 8)))
      {
        la_chan_window(ch);
        la_inp_tick = 0;
        la_draw_all();
      }

      continue;
    }
#endif
    //v1.01k6: Inputs: the Trace box shows / hides the channel at once, a tap elsewhere in the row opens its window
    if((la_view == LA_VIEW_INPUTS) && (ytouch >= LA_AREA_Y))
    {
      uint32 col = (xtouch >= LA_INP_COLX(1)) ? 1 : 0;
      uint32 rw  = (ytouch >= LA_INP_Y) ? ((ytouch - LA_INP_Y) / LA_INP_ROW) : 99;
      uint32 ch  = (col * 8) + rw;
      uint32 xr  = xtouch - LA_INP_COLX(col);

      uint32 ty  = ytouch;     //v1.01l3: the touch point before the release (xtouch / ytouch change with it, the l2 ALL failed so)

      la_inp_col_set(col);     //v1.01l4: the x positions of this column (as drawn)

      tp_i2c_wait_for_touch_release();

#if 0 //v1.01l3: All / None per column (below); xtouch / ytouch read after the release
      //v1.01l2: ALL: all channels shown, or all hidden when all are shown
      if(la_inp_ok && la_dev && la_fw_ok && (xtouch < (LA_INP_ALLX + LA_INP_ALLW + 6)) && (ytouch >= LA_INP_Y) &&
         (ytouch < (LA_INP_Y + (8 * LA_INP_ROW))))
      {
        uint32 k, n = la_inp_wide ? 16 : 8, set = la_set_now(), all = 1;

        for(k = 0; k < n; k++)
          if(la_ch_hide[set][k])
            all = 0;

        for(k = 0; k < n; k++)
          la_ch_hide[set][k] = all;

        la_settings_save();
        display_set_screen_buffer(displaybuffertmp);
        la_draw_inputs();
        la_show(0, LA_AREA_Y, 800, LA_INP_H + 1);
        continue;
      }
#endif
      //v1.01l3: All (upper half) / None (lower half) of the 8 channels of this column
      if(la_inp_ok && (rw < 8) && (ch < (la_inp_wide ? 16 : 8)) && (xr >= (LA_INP_AN_X - 4)) && (xr < (LA_INP_BOX - 6)) &&
         (xr < 0x80000000))
      {
        uint32 k, set = la_set_now(), hide = (ty >= (LA_INP_Y + 4 + (LA_INP_AN_H / 2)));

        for(k = 0; k < 8; k++)
          la_ch_hide[set][(col * 8) + k] = hide;

        la_settings_save();
        display_set_screen_buffer(displaybuffertmp);
        la_draw_inputs();
        la_show(0, LA_AREA_Y, 800, LA_INP_H + 1);
        continue;
      }

#if 0 //v1.01l3: xr = the touch before the release (wraps when left of the column)
      if(la_inp_ok && (rw < 8) && (ch < (la_inp_wide ? 16 : 8)) && (xtouch >= LA_INP_COLX(col)))
#endif
      if(la_inp_ok && (rw < 8) && (ch < (la_inp_wide ? 16 : 8)) && (xr < 0x80000000))     //v1.01l3
      {
        if(xr >= (LA_INP_BOX - 6))
        {
          la_ch_hide[la_set_now()][ch] ^= 1;
          la_settings_save();
          display_set_screen_buffer(displaybuffertmp);
          la_draw_inputs();
          la_show(0, LA_AREA_Y, 800, LA_INP_H + 1);
        }
        else
        {
          la_chan_window(ch);
          la_inp_tick = 0;
          la_draw_all();
        }
      }

      continue;
    }

    //Traces
    if((ytouch >= LA_AREA_Y) && (ytouch < (LA_AREA_Y + LA_AREA_H)))
    {
#if 0 //v1.01j2: cursors
      la_trace_drag();
#endif
      la_trace_touch();
      continue;
    }

    tp_i2c_wait_for_touch_release();
  }

  la_page_end();

  if(la_view == LA_VIEW_INPUTS)
    la_view = LA_VIEW_LOG;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
}
