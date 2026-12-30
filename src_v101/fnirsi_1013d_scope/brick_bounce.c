//v1.01h5: Brick Bounce, a small hidden game (hold the "SD & system" tab of the diagnostics for 1.5 s)

#include "types.h"
#include "brick_bounce.h"
#include "display_lib.h"
#include "font_structs.h"
#include "touchpanel.h"
#include "timer.h"
#include "variables.h"
#include "ff.h"                  //v1.01h8: the score list in \egg_log.txt
#include "decoder.h"            //v1.01h7: scope_text_keyboard (name for the score list)

extern DISPLAYDATA displaydata;     //display_lib.c (current font, for the text width)

//Width of a text in the current (variable width) font
static uint32 bb_text_w(const char *text)
{
  PFONTDATA        font = displaydata.font;
  PFONTINFORMATION info;
  uint32           width = 0;

  if(font->type != VARIABLE_WIDTH_FONT)
    return(0);

  while(*text)
  {
    info = check_char_in_vw_font(font->fontinformation, (uint16)(uint8)*text);

    if(info)
      width += info->fontmetrics[(uint8)*text - info->first_char].width;

    text++;
  }

  return(width);
}
//==============================================================================
//v1.01h5: Brick Bounce, a small hidden game: hold the "SD & system" tab of the diagnostics for 1.5 s.
//Rows of coloured bricks, a paddle moved by the finger, a ball; score, lives and level in the top bar, Close top right.
//The scene is kept in displaybuffertmp and only the changed rectangles are copied to the screen (no flicker).
//The caller redraws its page afterwards.
//==============================================================================

#define BB_W          800
#define BB_H          480
#define BB_BAR_H      36
#define BB_COLS       12
#define BB_ROWS       8
#define BB_BRICK_W    62
#define BB_BRICK_H    20
#define BB_GAP        4
#define BB_X0         6
#define BB_Y0         56
#define BB_PAD_Y      440
#define BB_PAD_H      12
#define BB_PAD_W      110
#define BB_BALL       10
#define BB_BG         0x00080C1C
#define BB_FP         256            //positions and speeds in 1/256 px (speeds per ms)
#define BB_CLOSE_X    700
#define BB_CLOSE_W    94
#define BB_MSG_Y      300
#define BB_MSG_H      60

static uint8  bb_brick[BB_ROWS][BB_COLS];
static int32  bb_bx, bb_by, bb_vx, bb_vy, bb_speed;
static int32  bb_pad_x;
static uint32 bb_score, bb_lives, bb_level, bb_left;

static const uint32 bb_row_color[BB_ROWS] = { 0x00FF3050, 0x00FF8020, 0x00FFD020, 0x0060E040, 0x0020D0C0, 0x003090FF, 0x009060FF, 0x00E050E0 };

//A filled rectangle of exactly w x h (display_fill_rect fills one more each way)
static void bb_fill(int32 x, int32 y, int32 w, int32 h, uint32 color)
{
  if(x < 0) { w += x; x = 0; }
  if(y < 0) { h += y; y = 0; }
  if((x + w) > BB_W) w = BB_W - x;
  if((y + h) > BB_H) h = BB_H - y;

  if((w <= 0) || (h <= 0))
    return;

  display_set_fg_color(color);
  display_fill_rect(x, y, w - 1, h - 1);
}

//The rectangle copied from the scene to the screen
static void bb_show(int32 x, int32 y, int32 w, int32 h)
{
  x -= 1; y -= 1; w += 2; h += 2;

  if(x < 0) { w += x; x = 0; }
  if(y < 0) { h += y; y = 0; }
  if((x + w) > BB_W) w = BB_W - x;
  if((y + h) > BB_H) h = BB_H - y;

  if((w <= 0) || (h <= 0))
    return;

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(x, y, w, h);
  display_set_screen_buffer(displaybuffertmp);
}

static void bb_utoa(char *d, uint32 v)
{
  char   t[12];
  uint32 n = 0;

  do
  {
    t[n++] = '0' + (v % 10);
    v /= 10;
  } while(v && (n < sizeof(t)));

  while(n)
    *d++ = t[--n];

  *d = 0;
}

static int32 bb_sqrt(int32 v)
{
  int32 r = 0, b = 1 << 30;

  if(v <= 0)
    return(0);

  while(b > v)
    b >>= 2;

  while(b)
  {
    if(v >= (r + b))
    {
      v -= r + b;
      r = (r >> 1) + b;
    }
    else
    {
      r >>= 1;
    }

    b >>= 2;
  }

  return(r);
}

static void bb_brick_draw(uint32 r, uint32 c)
{
  int32  x = BB_X0 + (c * (BB_BRICK_W + BB_GAP));
  int32  y = BB_Y0 + (r * (BB_BRICK_H + BB_GAP));
  uint32 col = bb_row_color[r];

  if(!bb_brick[r][c])
  {
    bb_fill(x, y, BB_BRICK_W, BB_BRICK_H, BB_BG);
    return;
  }

  display_set_fg_color(col);
  display_fill_rounded_rect(x, y, BB_BRICK_W - 1, BB_BRICK_H - 1, 4);

  //Light top edge and a darker bottom edge: a little relief
  display_set_fg_color(((col >> 1) & 0x007F7F7F) + 0x00808080);
  display_draw_horz_line(y + 2, x + 4, x + BB_BRICK_W - 6);
  display_set_fg_color((col >> 1) & 0x007F7F7F);
  display_draw_horz_line(y + BB_BRICK_H - 2, x + 4, x + BB_BRICK_W - 6);
}

//Background of a rectangle, the bricks it touches drawn again (the ball may have overlapped one)
static void bb_erase(int32 x, int32 y, int32 w, int32 h)
{
  int32 r, c;

  bb_fill(x, y, w, h, BB_BG);

  if((y + h) < BB_Y0 || y > (BB_Y0 + (BB_ROWS * (BB_BRICK_H + BB_GAP))))
    return;

  for(r = 0; r < BB_ROWS; r++)
  {
    int32 by = BB_Y0 + (r * (BB_BRICK_H + BB_GAP));

    if(((by + BB_BRICK_H) <= y) || (by >= (y + h)))
      continue;

    for(c = 0; c < BB_COLS; c++)
    {
      int32 bx = BB_X0 + (c * (BB_BRICK_W + BB_GAP));

      if(((bx + BB_BRICK_W) <= x) || (bx >= (x + w)) || !bb_brick[r][c])
        continue;

      bb_brick_draw(r, c);
    }
  }
}

static void bb_ball_draw(void)
{
  int32 x = bb_bx / BB_FP, y = bb_by / BB_FP;

  display_set_fg_color(0x00FFF0A0);
  display_fill_rounded_rect(x, y, BB_BALL - 1, BB_BALL - 1, 4);
  display_set_fg_color(WHITE_COLOR);
  display_fill_rect(x + 3, y + 2, 2, 1);
}

static void bb_paddle_draw(void)
{
  int32 x = bb_pad_x - (BB_PAD_W / 2);

  bb_fill(0, BB_PAD_Y - 2, BB_W, BB_PAD_H + 4, BB_BG);

  display_set_fg_color(0x0000B8E0);
  display_fill_rounded_rect(x, BB_PAD_Y, BB_PAD_W - 1, BB_PAD_H - 1, 5);
  display_set_fg_color(0x00FF60C0);
  display_fill_rounded_rect(x, BB_PAD_Y, 14, BB_PAD_H - 1, 5);
  display_fill_rounded_rect(x + BB_PAD_W - 15, BB_PAD_Y, 14, BB_PAD_H - 1, 5);
  display_set_fg_color(0x00C0F8FF);
  display_draw_horz_line(BB_PAD_Y + 2, x + 16, x + BB_PAD_W - 17);
}

#if 0 //v1.01h7: room for the Scores button
static void bb_bar_draw(void)
{
  char   t[24];
  uint32 i, x;

  bb_fill(0, 0, BB_W, BB_BAR_H, 0x00182040);

  //Coloured line under the bar
  for(i = 0; i < BB_ROWS; i++)
    bb_fill(i * 100, BB_BAR_H - 3, 100, 3, bb_row_color[i]);

  display_set_font(&font_5);
  display_set_fg_color(0x00FF8020);
  display_text(10, 5, (int8 *)"BRICK");
  x = 10 + bb_text_w("BRICK") + 8;
  display_set_fg_color(0x0020D0C0);
  display_text(x, 5, (int8 *)"BOUNCE");

  display_set_font(&font_3);
  display_set_fg_color(YELLOW_COLOR);
  display_text(240, 9, (int8 *)"Score");
  bb_utoa(t, bb_score);
  display_set_fg_color(WHITE_COLOR);
  display_text(290, 9, (int8 *)t);

  display_set_fg_color(0x0060E040);
  display_text(400, 9, (int8 *)"Level");
  bb_utoa(t, bb_level);
  display_set_fg_color(WHITE_COLOR);
  display_text(450, 9, (int8 *)t);

  //Lives as small balls
  display_set_fg_color(0x00FF3050);
  display_text(510, 9, (int8 *)"Lives");

  for(i = 0; (i < bb_lives) && (i < 8); i++)
  {
    display_set_fg_color(0x00FFF0A0);
    display_fill_rounded_rect(560 + (i * 16), 12, BB_BALL - 1, BB_BALL - 1, 4);
  }

  //Close
  display_set_fg_color(0x00B02030);
  display_fill_rounded_rect(BB_CLOSE_X, 3, BB_CLOSE_W, BB_BAR_H - 10, 4);
  display_set_fg_color(WHITE_COLOR);
  display_text(BB_CLOSE_X + ((BB_CLOSE_W - bb_text_w("Close")) / 2), 8, (int8 *)"Close");
}
#endif
#define BB_SCORES_X   596             //v1.01h7: Scores button in the bar
#define BB_SCORES_W   96

//v1.01h7: (copy of h5, changed) the bar with Score, Level, Lives, Scores and Close
static void bb_bar_draw(void)
{
  char   t[24];
  uint32 i, x;

  bb_fill(0, 0, BB_W, BB_BAR_H, 0x00182040);

  //Coloured line under the bar
  for(i = 0; i < BB_ROWS; i++)
    bb_fill(i * 100, BB_BAR_H - 3, 100, 3, bb_row_color[i]);

  display_set_font(&font_5);
  display_set_fg_color(0x00FF8020);
  display_text(10, 5, (int8 *)"BRICK");
  x = 10 + bb_text_w("BRICK") + 8;
  display_set_fg_color(0x0020D0C0);
  display_text(x, 5, (int8 *)"BOUNCE");

  display_set_font(&font_3);
  display_set_fg_color(YELLOW_COLOR);
  display_text(220, 9, (int8 *)"Score");
  bb_utoa(t, bb_score);
  display_set_fg_color(WHITE_COLOR);
  display_text(268, 9, (int8 *)t);

  display_set_fg_color(0x0060E040);
  display_text(350, 9, (int8 *)"Level");
  bb_utoa(t, bb_level);
  display_set_fg_color(WHITE_COLOR);
  display_text(398, 9, (int8 *)t);

  //Lives as small balls
  display_set_fg_color(0x00FF3050);
  display_text(440, 9, (int8 *)"Lives");

  for(i = 0; (i < bb_lives) && (i < 6); i++)
  {
    display_set_fg_color(0x00FFF0A0);
    display_fill_rounded_rect(488 + (i * 16), 12, BB_BALL - 1, BB_BALL - 1, 4);
  }

  //Scores
  display_set_fg_color(0x00305090);
  display_fill_rounded_rect(BB_SCORES_X, 3, BB_SCORES_W, BB_BAR_H - 10, 4);
  display_set_fg_color(WHITE_COLOR);
  display_text(BB_SCORES_X + ((BB_SCORES_W - bb_text_w("Score list")) / 2), 8, (int8 *)"Score list");     //v1.01h8 (was Scores)

  //Close
  display_set_fg_color(0x00B02030);
  display_fill_rounded_rect(BB_CLOSE_X, 3, BB_CLOSE_W, BB_BAR_H - 10, 4);
  display_set_fg_color(WHITE_COLOR);
  display_text(BB_CLOSE_X + ((BB_CLOSE_W - bb_text_w("Close")) / 2), 8, (int8 *)"Close");
}

//==============================================================================
//v1.01h7: score list, the 10 best games with the player's name, kept in the free raw SD sector 712 (before the scope
//firmware at 750, outside the FAT; map in Handoff/HANDOFF_index.md chapter 5):
//  word 0 magic 'BBHS', 1 version 1, 2 checksum of the words 3..127, 3..62 ten entries of 6 words (score, level,
//  name 16 bytes), 63..66 the last name typed (proposed next time)
//==============================================================================

#define BB_SCORE_SECTOR  712
#define BB_SCORE_MAGIC   0x53484242
#define BB_TOP           10
#define BB_NAME_LEN      12

typedef struct
{
  uint32 score;
  uint32 level;
  char   name[16];
} BBSCORE;

static BBSCORE bb_top[BB_TOP];
static char    bb_last_name[16] = "Player";
#if 0 //v1.01h8
static uint32  bb_sec[128];
#endif

static void bb_copy(char *d, const char *s, uint32 size)
{
  uint32 i;

  for(i = 0; (i + 1) < size && s[i]; i++)
    d[i] = s[i];

  d[i] = 0;
}

#if 0 //v1.01h8: no SD sector, the scores are in \egg_log.txt (bb_file_load / bb_file_save below); no diagnostics tab
static uint32 bb_sec_sum(void)
{
  uint32 i, sum = 0;

  for(i = 3; i < 128; i++)
    sum += bb_sec[i] ^ (i * 0x9E37);

  return(sum);
}

static void bb_top_load(void)
{
  uint32 i;
  uint8 *b = (uint8 *)bb_sec;

  for(i = 0; i < BB_TOP; i++)
  {
    bb_top[i].score = 0;
    bb_top[i].level = 0;
    bb_top[i].name[0] = 0;
  }

  if((sd_card_read(BB_SCORE_SECTOR, 1, (uint8 *)bb_sec) != SD_OK) || (bb_sec[0] != BB_SCORE_MAGIC) || (bb_sec[1] != 1) || (bb_sec[2] != bb_sec_sum()))
    return;

  for(i = 0; i < BB_TOP; i++)
  {
    bb_top[i].score = bb_sec[3 + (i * 6)];
    bb_top[i].level = bb_sec[4 + (i * 6)];
    bb_copy(bb_top[i].name, (const char *)&b[(5 + (i * 6)) * 4], BB_NAME_LEN + 1);
  }

  if(b[63 * 4])
    bb_copy(bb_last_name, (const char *)&b[63 * 4], BB_NAME_LEN + 1);
}

static void bb_top_save(void)
{
  uint32 i, k;
  uint8 *b = (uint8 *)bb_sec;

  for(i = 0; i < 128; i++)
    bb_sec[i] = 0;

  bb_sec[0] = BB_SCORE_MAGIC;
  bb_sec[1] = 1;

  for(i = 0; i < BB_TOP; i++)
  {
    bb_sec[3 + (i * 6)] = bb_top[i].score;
    bb_sec[4 + (i * 6)] = bb_top[i].level;

    for(k = 0; (k < BB_NAME_LEN) && bb_top[i].name[k]; k++)
      b[((5 + (i * 6)) * 4) + k] = bb_top[i].name[k];
  }

  for(k = 0; (k < BB_NAME_LEN) && bb_last_name[k]; k++)
    b[(63 * 4) + k] = bb_last_name[k];

  bb_sec[2] = bb_sec_sum();
  sd_card_write(BB_SCORE_SECTOR, 1, (uint8 *)bb_sec);
}

//v1.01h7: for the diagnostics (tab Game)
uint32 brick_bounce_top_load(void)
{
  uint32 i, n = 0;

  bb_top_load();

  for(i = 0; i < BB_TOP; i++)
    if(bb_top[i].score)
      n++;

  return(n);
}

uint32 brick_bounce_top_entry(uint32 i, char *name, uint32 *score, uint32 *level)
{
  if((i >= BB_TOP) || !bb_top[i].score)
    return(0);

  bb_copy(name, bb_top[i].name, 16);
  *score = bb_top[i].score;
  *level = bb_top[i].level;
  return(1);
}

#endif

//==============================================================================
//v1.01h8: \egg_log.txt in the root of the SD card: how to start and play, then the TOP 10 written by the game
//(lines "rank;score;level;name", "last;name" = the name proposed next time). Read when the game starts (made when
//missing), written after a new TOP 10 score. No raw SD sector is used.
//==============================================================================

#define BB_FILE        "\\egg_log.txt"
#define BB_FILE_SIZE   3072

static char bb_fbuf[BB_FILE_SIZE + 1];

static const char *bb_help[] =
{
  "Brick Bounce - hidden game of the FNIRSI 1013D firmware (egg log)",
  "",
  "How to start:",
  "  Diagnostics (main menu), hold the tab SD & system for 1.5 s.",
  "",
  "How to play:",
  "  Before the game the score list is shown, tap to go on.",
  "  Drag the paddle with a finger, lift the finger: the ball flies.",
  "  The ball bounces by where it hits the paddle.",
  "  Upper rows of bricks give more points (80 .. 10).",
  "  3 lives; a clear wall = next level with a faster ball.",
  "  A TOP 10 score asks for your name (keyboard).",
  "  Score list (top bar): the list and this help, Close: leave the game.",
  "",
  "TOP 10 (rank;score;level;name), written by the game:",
  0
};

static char *bb_put(char *p, const char *t)
{
  while(*t && (p < &bb_fbuf[BB_FILE_SIZE - 2]))
    *p++ = *t++;

  return(p);
}

static uint32 bb_atou(const char **p)
{
  uint32 v = 0;

  while((**p >= '0') && (**p <= '9'))
  {
    v = (v * 10) + (**p - '0');
    (*p)++;
  }

  return(v);
}

static void bb_file_save(void)
{
  FIL    fp;
  UINT   wr;
  char  *p = bb_fbuf;
  char   t[12];
  uint32 i;

  for(i = 0; bb_help[i]; i++)
  {
    p = bb_put(p, bb_help[i]);
    p = bb_put(p, "\r\n");
  }

  for(i = 0; i < BB_TOP; i++)
  {
    if(!bb_top[i].score)
      continue;

    bb_utoa(t, i + 1);
    p = bb_put(p, t);
    p = bb_put(p, ";");
    bb_utoa(t, bb_top[i].score);
    p = bb_put(p, t);
    p = bb_put(p, ";");
    bb_utoa(t, bb_top[i].level);
    p = bb_put(p, t);
    p = bb_put(p, ";");
    p = bb_put(p, bb_top[i].name);
    p = bb_put(p, "\r\n");
  }

  p = bb_put(p, "last;");
  p = bb_put(p, bb_last_name);
  p = bb_put(p, "\r\n");

  if(f_open(&fp, BB_FILE, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
    return;

  f_write(&fp, bb_fbuf, p - bb_fbuf, &wr);
  f_close(&fp);
}

static void bb_top_load(void)
{
  FIL         fp;
  UINT        got = 0;
  const char *p;
  uint32      i;

  for(i = 0; i < BB_TOP; i++)
  {
    bb_top[i].score = 0;
    bb_top[i].level = 0;
    bb_top[i].name[0] = 0;
  }

  if(f_open(&fp, BB_FILE, FA_READ) != FR_OK)
  {
    //Not there yet: made with the help and an empty list
    bb_file_save();
    return;
  }

  if(f_read(&fp, bb_fbuf, BB_FILE_SIZE, &got) != FR_OK)
    got = 0;

  f_close(&fp);
  bb_fbuf[got] = 0;

  //Lines "rank;score;level;name" and "last;name"
  for(p = bb_fbuf; *p; )
  {
    const char *e = p;

    while(*e && (*e != '\r') && (*e != '\n'))
      e++;

    if((p[0] >= '0') && (p[0] <= '9'))
    {
      const char *q = p;
      uint32      rank = bb_atou(&q), score = 0, level = 0, k = 0;

      if(*q == ';') { q++; score = bb_atou(&q); }
      if(*q == ';') { q++; level = bb_atou(&q); }

      if((*q == ';') && (rank >= 1) && (rank <= BB_TOP))
      {
        q++;
        bb_top[rank - 1].score = score;
        bb_top[rank - 1].level = level;

        while((q < e) && (k < BB_NAME_LEN))
          bb_top[rank - 1].name[k++] = *q++;

        bb_top[rank - 1].name[k] = 0;
      }
    }
    else if((p[0] == 'l') && (p[1] == 'a') && (p[2] == 's') && (p[3] == 't') && (p[4] == ';'))
    {
      uint32 k = 0;

      p += 5;

      while((p < e) && (k < BB_NAME_LEN))
        bb_last_name[k++] = *p++;

      if(k)
        bb_last_name[k] = 0;
    }

    p = e;

    while((*p == '\r') || (*p == '\n'))
      p++;
  }
}

static void bb_top_save(void)
{
  bb_file_save();
}

//Place of a score in the list (BB_TOP = not in it)
static uint32 bb_top_place(uint32 score)
{
  uint32 i;

  if(!score)
    return(BB_TOP);

  for(i = 0; i < BB_TOP; i++)
    if(score > bb_top[i].score)
      return(i);

  return(BB_TOP);
}

#if 0 //v1.01h8: the list with the help over the whole game area
//The list in a panel over the game; mark = the new entry (BB_TOP = none). Waits for a tap.
static void bb_top_show(uint32 mark)
{
  static const uint32 rank_color[3] = { 0x00FFD020, 0x00C8C8D8, 0x00E08040 };
  int32  px = 160, py = 52, pw = 480, ph = 400;
  uint32 i;
  char   t[16];

  display_set_screen_buffer(displaybuffertmp);

  display_set_fg_color(0x00101830);
  display_fill_rounded_rect(px, py, pw, ph, 8);
  display_set_fg_color(0x0020D0C0);
  display_draw_rounded_rect(px, py, pw, ph, 8);
  display_draw_rounded_rect(px + 1, py + 1, pw - 2, ph - 2, 7);

  display_set_font(&font_5);
  display_set_fg_color(0x00FF8020);
  display_text(px + ((pw - bb_text_w("TOP 10")) / 2), py + 10, (int8 *)"TOP 10");

  display_set_font(&font_3);
  display_set_fg_color(0x008090B0);
  display_text(px + 30, py + 46, (int8 *)"#");
  display_text(px + 70, py + 46, (int8 *)"Name");
  display_text(px + 300, py + 46, (int8 *)"Level");
  display_text(px + pw - 30 - bb_text_w("Score"), py + 46, (int8 *)"Score");

  for(i = 0; i < BB_TOP; i++)
  {
    int32  y = py + 70 + (i * 28);
    uint32 c = (i < 3) ? rank_color[i] : WHITE_COLOR;

    if(i == mark)
    {
      display_set_fg_color(0x00505010);
      display_fill_rounded_rect(px + 16, y - 3, pw - 32, 24, 4);
      c = YELLOW_COLOR;
    }

    display_set_fg_color(bb_row_color[i % BB_ROWS]);
    display_fill_rounded_rect(px + 22, y + 3, 7, 7, 3);

    bb_utoa(t, i + 1);
    display_set_fg_color(c);
    display_text(px + 36, y, (int8 *)t);

    if(bb_top[i].score)
    {
      display_text(px + 70, y, (int8 *)bb_top[i].name);
      bb_utoa(t, bb_top[i].level);
      display_text(px + 316, y, (int8 *)t);
      bb_utoa(t, bb_top[i].score);
      display_text(px + pw - 30 - bb_text_w(t), y, (int8 *)t);
    }
    else
    {
      display_set_fg_color(0x00505870);
      display_text(px + 70, y, (int8 *)"-");
    }
  }

  display_set_fg_color(0x00B0B8D0);
  display_text(px + ((pw - bb_text_w("tap to continue")) / 2), py + ph - 26, (int8 *)"tap to continue");

  bb_show(px, py, pw, ph);

  tp_i2c_wait_for_touch_release();

  do
    tp_i2c_read_status();
  while(!havetouch);

  tp_i2c_wait_for_touch_release();
}
#endif

//v1.01h8: (copy of h7, changed) the score list and the help over the whole game area; mark = the new entry
//(BB_TOP = none). Waits for a tap.
static void bb_top_show(uint32 mark)
{
  static const uint32 rank_color[3] = { 0x00FFD020, 0x00C8C8D8, 0x00E08040 };
  static const char *help[] =
  {
    "How to start:",
    "Diagnostics, hold the tab",
    "SD & system for 1.5 s",
    "",
    "How to play:",
    "drag the paddle with a finger,",
    "lift it: the ball flies",
    "it bounces by where it hits",
    "upper rows: more points",
    "3 lives, clear wall = next",
    "level, faster ball",
    "TOP 10 score: your name",
    "Close (top right): leave",
    0
  };
  int32  px = 12, py = 44, pw = 776, ph = 424, tx = 24, tw = 470, hx = 512;
  uint32 i;
  char   t[16];

  display_set_screen_buffer(displaybuffertmp);

  display_set_fg_color(0x00101830);
  display_fill_rounded_rect(px, py, pw, ph, 8);
  display_set_fg_color(0x0020D0C0);
  display_draw_rounded_rect(px, py, pw, ph, 8);
  display_draw_rounded_rect(px + 1, py + 1, pw - 2, ph - 2, 7);

  //Left: TOP 10
  display_set_font(&font_5);
  display_set_fg_color(0x00FF8020);
  display_text(tx + ((tw - bb_text_w("SCORE LIST")) / 2), py + 10, (int8 *)"SCORE LIST");

  display_set_font(&font_3);
  display_set_fg_color(0x008090B0);
  display_text(tx + 18, py + 46, (int8 *)"#");
  display_text(tx + 58, py + 46, (int8 *)"Name");
  display_text(tx + 280, py + 46, (int8 *)"Level");
  display_text(tx + tw - 20 - bb_text_w("Score"), py + 46, (int8 *)"Score");

  for(i = 0; i < BB_TOP; i++)
  {
    int32  y = py + 70 + (i * 28);
    uint32 c = (i < 3) ? rank_color[i] : WHITE_COLOR;

    if(i == mark)
    {
      display_set_fg_color(0x00505010);
      display_fill_rounded_rect(tx + 4, y - 3, tw - 8, 24, 4);
      c = YELLOW_COLOR;
    }

    display_set_fg_color(bb_row_color[i % BB_ROWS]);
    display_fill_rounded_rect(tx + 10, y + 3, 7, 7, 3);

    bb_utoa(t, i + 1);
    display_set_fg_color(c);
    display_text(tx + 24, y, (int8 *)t);

    if(bb_top[i].score)
    {
      display_text(tx + 58, y, (int8 *)bb_top[i].name);
      bb_utoa(t, bb_top[i].level);
      display_text(tx + 296, y, (int8 *)t);
      bb_utoa(t, bb_top[i].score);
      display_text(tx + tw - 20 - bb_text_w(t), y, (int8 *)t);
    }
    else
    {
      display_set_fg_color(0x00505870);
      display_text(tx + 58, y, (int8 *)"-");
    }
  }

  //Right: how to start and play
  display_set_fg_color(0x00305070);
  display_draw_vert_line(hx - 10, py + 14, py + ph - 40);

  display_set_font(&font_3);

  for(i = 0; help[i]; i++)
  {
    display_set_fg_color(((i == 0) || (i == 4)) ? 0x0020D0C0 : 0x00D0D8E8);
    display_text(hx, py + 14 + (i * 26), (int8 *)help[i]);
  }

  display_set_fg_color(0x00B0B8D0);
  display_text(px + ((pw - bb_text_w("tap to continue")) / 2), py + ph - 28, (int8 *)"tap to continue");

  bb_show(px, py, pw, ph);

  tp_i2c_wait_for_touch_release();

  do
    tp_i2c_read_status();
  while(!havetouch);

  tp_i2c_wait_for_touch_release();
}

static void bb_message(const char *l1, uint32 c1, const char *l2)
{
  bb_fill(0, BB_MSG_Y, BB_W, BB_MSG_H, BB_BG);

  if(l1)
  {
    display_set_font(&font_5);
    display_set_fg_color(c1);
    display_text((BB_W - bb_text_w(l1)) / 2, BB_MSG_Y + 4, (int8 *)l1);
  }

  if(l2)
  {
    display_set_font(&font_3);
    display_set_fg_color(0x00B0B8D0);
    display_text((BB_W - bb_text_w(l2)) / 2, BB_MSG_Y + 36, (int8 *)l2);
  }

  bb_show(0, BB_MSG_Y, BB_W, BB_MSG_H);
}

static void bb_bricks_new(void)
{
  uint32 r, c;

  for(r = 0; r < BB_ROWS; r++)
    for(c = 0; c < BB_COLS; c++)
      bb_brick[r][c] = 1;

  bb_left = BB_ROWS * BB_COLS;
}

//Ball on the paddle, waiting for the launch
static void bb_ball_on_paddle(void)
{
  bb_bx = (bb_pad_x - (BB_BALL / 2)) * BB_FP;
  bb_by = (BB_PAD_Y - BB_BALL - 1) * BB_FP;
}

//The whole scene drawn and shown
static void bb_scene(void)
{
  uint32 r, c;

  display_set_screen_buffer(displaybuffertmp);
  bb_fill(0, 0, BB_W, BB_H, BB_BG);
  bb_bar_draw();

  for(r = 0; r < BB_ROWS; r++)
    for(c = 0; c < BB_COLS; c++)
      if(bb_brick[r][c])
        bb_brick_draw(r, c);

  bb_paddle_draw();
  bb_ball_draw();
  bb_show(0, 0, BB_W, BB_H);
}

//Launch: speed by the level, a little to the left or right
static void bb_launch(void)
{
  bb_speed = 90 + ((bb_level - 1) * 12);

  if(bb_speed > 200)
    bb_speed = 200;

  bb_vx = (timer0_get_ticks() & 1) ? (bb_speed / 2) : -(bb_speed / 2);
  bb_vy = -bb_sqrt((bb_speed * bb_speed) - (bb_vx * bb_vx));
}

//One small step of the ball: walls, paddle, bricks. 1 = the ball is lost
static uint32 bb_step(int32 dx, int32 dy, uint32 *barchanged)
{
  int32 x, y, r, c;

  bb_bx += dx;
  bb_by += dy;

  x = bb_bx / BB_FP;
  y = bb_by / BB_FP;

  //Walls
  if(x < 0)
  {
    bb_bx = 0;
    bb_vx = (bb_vx < 0) ? -bb_vx : bb_vx;
  }
  else if(x > (BB_W - BB_BALL))
  {
    bb_bx = (BB_W - BB_BALL) * BB_FP;
    bb_vx = (bb_vx > 0) ? -bb_vx : bb_vx;
  }

  if(y < BB_BAR_H)
  {
    bb_by = BB_BAR_H * BB_FP;
    bb_vy = (bb_vy < 0) ? -bb_vy : bb_vy;
  }

  if(y > BB_H)
    return(1);

  x = bb_bx / BB_FP;
  y = bb_by / BB_FP;

  //Paddle: the angle by where the ball hits it
  if((bb_vy > 0) && ((y + BB_BALL) >= BB_PAD_Y) && (y <= (BB_PAD_Y + BB_PAD_H)) &&
     ((x + BB_BALL) >= (bb_pad_x - (BB_PAD_W / 2))) && (x <= (bb_pad_x + (BB_PAD_W / 2))))
  {
    int32 off = (x + (BB_BALL / 2)) - bb_pad_x;     //-60 .. 60

    bb_vx = (bb_speed * off * 85) / ((BB_PAD_W / 2) * 100);

    if(bb_vx > ((bb_speed * 85) / 100))  bb_vx = (bb_speed * 85) / 100;
    if(bb_vx < -((bb_speed * 85) / 100)) bb_vx = -((bb_speed * 85) / 100);

    bb_vy = -bb_sqrt((bb_speed * bb_speed) - (bb_vx * bb_vx));
    bb_by = (BB_PAD_Y - BB_BALL - 1) * BB_FP;
    return(0);
  }

  //Bricks: the first one the ball overlaps
  for(r = 0; r < BB_ROWS; r++)
  {
    int32 by = BB_Y0 + (r * (BB_BRICK_H + BB_GAP));

    if(((by + BB_BRICK_H) <= y) || (by >= (y + BB_BALL)))
      continue;

    for(c = 0; c < BB_COLS; c++)
    {
      int32 bx = BB_X0 + (c * (BB_BRICK_W + BB_GAP));
      int32 ox, oy;

      if(!bb_brick[r][c] || ((bx + BB_BRICK_W) <= x) || (bx >= (x + BB_BALL)))
        continue;

      //Overlap each way: the smaller one decides the side that was hit
      ox = ((x + BB_BALL) < (bx + BB_BRICK_W) ? (x + BB_BALL) : (bx + BB_BRICK_W)) - ((x > bx) ? x : bx);
      oy = ((y + BB_BALL) < (by + BB_BRICK_H) ? (y + BB_BALL) : (by + BB_BRICK_H)) - ((y > by) ? y : by);

      if(ox < oy)
        bb_vx = -bb_vx;
      else
        bb_vy = -bb_vy;

      bb_brick[r][c] = 0;
      bb_left--;
      bb_score += (BB_ROWS - r) * 10;
      *barchanged = 1;

      bb_brick_draw(r, c);
      bb_show(bx, by, BB_BRICK_W, BB_BRICK_H);
      return(0);
    }
  }

  return(0);
}

void scope_brick_bounce(void)
{
  uint32 last, waiting = 1, over = 0, touched = 0;
  int32  pad_drawn = -1;     //v1.01h6: where the paddle is on the screen

  tp_i2c_wait_for_touch_release();

  bb_top_load();     //v1.01h7
  bb_score = 0;
  bb_lives = 3;
  bb_level = 1;
  bb_pad_x = BB_W / 2;
  bb_vx = bb_vy = 0;
  bb_speed = 90;
  bb_bricks_new();
  bb_ball_on_paddle();
  bb_scene();
  bb_top_show(BB_TOP);     //v1.01h8: the score list before the game
  bb_scene();
  bb_message("Ready?", 0x0020D0C0, "drag the paddle with your finger, lift it to launch the ball");

  last = timer0_get_ticks();

  while(1)
  {
    uint32 now, dt, barchanged = 0;
#if 0 //v1.01h6: opad replaced by pad_drawn
    int32  ox = bb_bx / BB_FP, oy = bb_by / BB_FP, opad = bb_pad_x;
#endif
    int32  ox = bb_bx / BB_FP, oy = bb_by / BB_FP;

    tp_i2c_read_status();

    //Close
    if(havetouch && (ytouch < BB_BAR_H) && (xtouch >= BB_CLOSE_X))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    //v1.01h7: Scores: the list over the game (paused), then the game as it was
    if(havetouch && (ytouch < BB_BAR_H) && (xtouch >= BB_SCORES_X) && (xtouch < (BB_SCORES_X + BB_SCORES_W)))
    {
      bb_top_show(BB_TOP);
      bb_scene();

      if(over)
        bb_message("GAME OVER", 0x00FF3050, "tap to play again, Close to leave");
      else if(waiting)
        bb_message("Ready?", 0x0020D0C0, "lift the finger to launch the ball");

      touched = 0;
      last = timer0_get_ticks();
      continue;
    }

    //Game over: a tap starts again
    if(over)
    {
      if(havetouch)
        touched = 1;
      else if(touched)
      {
        touched = 0;
        over = 0;
        waiting = 1;
        bb_score = 0;
        bb_lives = 3;
        bb_level = 1;
        bb_bricks_new();
        bb_ball_on_paddle();
        bb_scene();
        bb_message("Ready?", 0x0020D0C0, "lift the finger to launch the ball");
        last = timer0_get_ticks();
      }

      continue;
    }

    //Paddle follows the finger
    if(havetouch && (ytouch > BB_BAR_H))
    {
      bb_pad_x = xtouch;

      if(bb_pad_x < (BB_PAD_W / 2))
        bb_pad_x = BB_PAD_W / 2;

      if(bb_pad_x > (BB_W - (BB_PAD_W / 2)))
        bb_pad_x = BB_W - (BB_PAD_W / 2);

      touched = 1;
    }

    now = timer0_get_ticks();
    dt = now - last;

    if(dt < 8)
      continue;

    last = now;

    if(dt > 30)
      dt = 30;

    if(waiting)
    {
      //The ball rides on the paddle; lifting the finger launches it
      bb_ball_on_paddle();

      if(!havetouch && touched)
      {
        touched = 0;
        waiting = 0;
        bb_launch();
        bb_message(0, 0, 0);
      }
    }
    else
    {
      int32  mx = bb_vx * (int32)dt, my = bb_vy * (int32)dt;
      int32  ax = (mx < 0) ? -mx : mx, ay = (my < 0) ? -my : my;
      int32  n = (((ax > ay) ? ax : ay) / (3 * BB_FP)) + 1, i;
      uint32 lost = 0;

      for(i = 0; (i < n) && !lost; i++)
      {
        //Speed may change at a bounce: each step with the current speed
        lost = bb_step((bb_vx * (int32)dt) / n, (bb_vy * (int32)dt) / n, &barchanged);

        if(bb_left == 0)
          break;
      }

      if(lost)
      {
        bb_erase(ox, oy, BB_BALL, BB_BALL);
        bb_show(ox, oy, BB_BALL, BB_BALL);

        if(bb_lives)
          bb_lives--;

        bb_bar_draw();
        bb_show(0, 0, BB_W, BB_BAR_H);

        if(bb_lives == 0)
        {
          uint32 place = bb_top_place(bb_score);

          //v1.01h7: a place in the score list: the name with the keyboard, saved, the list shown
          if(place < BB_TOP)
          {
            char   name[16];
            char   title[64];
            uint32 k;

            bb_copy(name, bb_last_name, sizeof(name));
            bb_copy(title, "New high score ", sizeof(title));
            bb_utoa(title + 15, bb_score);
            for(k = 0; title[k]; k++);
            bb_copy(title + k, "! Your name for the TOP 10", sizeof(title) - k);

            tp_i2c_wait_for_touch_release();

            if(scope_text_keyboard(title, name, BB_NAME_LEN))
              bb_copy(bb_last_name, name, sizeof(bb_last_name));

            for(k = BB_TOP - 1; k > place; k--)
              bb_top[k] = bb_top[k - 1];

            bb_top[place].score = bb_score;
            bb_top[place].level = bb_level;
            bb_copy(bb_top[place].name, bb_last_name, sizeof(bb_top[place].name));
            bb_top_save();

            bb_ball_on_paddle();
            bb_scene();
            bb_top_show(place);
            bb_scene();
          }

          over = 1;
          touched = 0;
          bb_message("GAME OVER", 0x00FF3050, "tap to play again, Close to leave");
          continue;
        }

        waiting = 1;
        touched = 0;
        bb_ball_on_paddle();
        bb_message("Ball lost", 0x00FF8020, "lift the finger to launch the next one");
        barchanged = 0;
      }
      else if(bb_left == 0)
      {
        //Level done: more speed, a new wall
        bb_level++;
        bb_bricks_new();
        waiting = 1;
        touched = 0;
        bb_ball_on_paddle();
        bb_scene();
        bb_message("Well done!", 0x0060E040, "next level, lift the finger to launch");
        continue;
      }
    }

    //Changed parts: the old ball away, the paddle row, the new ball
    bb_erase(ox, oy, BB_BALL, BB_BALL);

#if 0 //v1.01h6: opad was taken after the last frame, a move read between two frames (dt < 8 ms) was lost
    if((opad != bb_pad_x) || waiting)
      bb_paddle_draw();
#endif
    //v1.01h6: the paddle drawn whenever it is not where it was drawn last
    if(pad_drawn != bb_pad_x)
      bb_paddle_draw();

    bb_ball_draw();

    bb_show(ox, oy, BB_BALL, BB_BALL);

#if 0 //v1.01h6
    if((opad != bb_pad_x) || waiting)
      bb_show(0, BB_PAD_Y - 2, BB_W, BB_PAD_H + 4);
#endif
    if(pad_drawn != bb_pad_x)
    {
      bb_show(0, BB_PAD_Y - 2, BB_W, BB_PAD_H + 4);
      pad_drawn = bb_pad_x;
    }

    bb_show(bb_bx / BB_FP, bb_by / BB_FP, BB_BALL, BB_BALL);

    if(barchanged)
    {
      bb_bar_draw();
      bb_show(0, 0, BB_W, BB_BAR_H);
    }
  }

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
}
