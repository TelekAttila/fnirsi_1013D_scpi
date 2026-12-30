/*
 * Click nbfs://nbhost/SystemFileSystem/Templates/Licenses/license-default.txt to change this license
 * Click nbfs://nbhost/SystemFileSystem/Templates/cFiles/file.c to edit this template
 */

//----------------------------------------------------------------------------------------------------------------------------------
#include "types.h"
#include "menu.h"
#include "test.h"
#include "scope_functions.h"
#include "statemachine.h"
#include "touchpanel.h"
#include "timer.h"
#include "fpga_control.h"
#include "spi_control.h"
#include "sd_card_interface.h"  //only diagnostic menu?
#include "display_lib.h"
#include "ff.h"
#include "DS3231.h"

#include "usb_interface.h"
#include "variables.h"

#include "sin_cos_math.h"
#include  "ref_and_math.h"

#include <string.h>

//v1.01a1: the REF buffers are UINT32_SAMPLE_BUFFER_SIZE words = 16380 bytes, SAMPLE_COUNT (16382) went 2 bytes past
//them when a REF file was read or a channel copied. The files keep SAMPLE_COUNT bytes (the last 2 are not read back).
//v1.01d6: UINT32_SAMPLE_BUFFER_SIZE rounded up, the buffers hold 16384 bytes now (a file read stops at its end)
#define REF_BUFFER_BYTES    (UINT32_SAMPLE_BUFFER_SIZE * 4)

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01k1: the record length and the trigger index of each REF slot (1..8; 0 = not known: a REF of an older file, drawn
//as before with the live record). Set by CHx -> REF and by a .ref file with REF_SAMPLES_MAGIC, swapped with the other REF
//set (normal / logger roll) by scope_ref_len_swap. A REF is drawn only over its own samples, its trigger index on the
//live trigger index (disp_trigger_index): also with another record length, Trigger position or an open .wav file.
static uint16 ref_len[9]      = { 0 };
static uint16 ref_trig[9]     = { 0 };
static uint16 ref_len_bak[9]  = { 0 };
static uint16 ref_trig_bak[9] = { 0 };

void scope_ref_len_swap(void)
{
  uint32 i;
  uint16 t;

  for(i = 0; i < 9; i++)
  {
    t = ref_len[i];  ref_len[i]  = ref_len_bak[i];  ref_len_bak[i]  = t;
    t = ref_trig[i]; ref_trig[i] = ref_trig_bak[i]; ref_trig_bak[i] = t;
  }
}

//The live index of buffer index 0 of a REF (0 for a REF of unknown length)
static int32 ref_offset(uint32 slot)
{
  if((slot > 8) || !ref_len[slot])
    return(0);

  return((int32)disp_trigger_index - (int32)ref_trig[slot]);
}

//Draw s (linear trace) only over its buffer indices blo .. bhi - 1, buffer index j on the live index j + off: the
//display window (disp_first_sample, disp_xstart, disp_xend) is narrowed for the call and put back after it
static void ref_draw_part(PCHANNELSETTINGS s, int32 off, int32 blo, int32 bhi)
{
  int32 sf = disp_first_sample, sxs = disp_xstart, sxe = disp_xend;
  int32 bf = sf - off, xe;

  if((bhi - blo) < 2)
    return;

  //Starts later on the screen: its first sample on its own x
  if(bf < blo)
  {
    disp_xstart = sxs + (int32)(((double)(blo - bf) * disp_xpos_per_sample) + 0.5);
    bf = blo;
  }

  //Ends earlier: the last pixel reads at most index bhi - 1 (the trace reads a pixel's samples ahead)
  xe = disp_xstart + (int32)((double)(bhi - 1 - bf) * disp_xpos_per_sample);

  if(xe > sxe)
    xe = sxe;

  if((bf < bhi) && (xe > (disp_xstart + 1)) && (disp_xstart < sxe))
  {
    disp_first_sample = bf;
    disp_xend         = xe;
    scope_display_channel_linear_trace(s);
  }

  disp_first_sample = sf;
  disp_xstart       = sxs;
  disp_xend         = sxe;
}

static void ref_draw(PCHANNELSETTINGS s, uint32 slot)
{
  if(!ref_len[slot])
  {
    scope_display_channel_linear_trace(s);
    return;
  }

  ref_draw_part(s, ref_offset(slot), 0, ref_len[slot]);
}

//The common live index range of the math sources (REF1 / REF2 by their length and trigger), drawn only there
static int32 math_lo = 0, math_hi = MAX_SAMPLE_BUFFER_SIZE;



//----------------------------------------------------------------------------------------------------------------------------------
void display_REFx_data(void)  //display 
{
    //v1.00z7: the REF set of the normal time base in the slots
    scope_refset_sync();

  
    //Check if REF1 CH1 is enabled
    if(scopesettings.ref1 && !scope_ref_is_roll(&scopesettings.ch_ref1))     //v1.00z5: not a REF of the logger roll     
    {  
      //Set color trace
      display_set_fg_color(scopesettings.ch_ref1.color);
#if 0 //v1.01k1: only over its own samples, aligned by its trigger
      scope_display_channel_linear_trace(&scopesettings.ch_ref1);
#endif
      ref_draw(&scopesettings.ch_ref1, 1);     //v1.01k1
    }
    
    //Check if REF2 CH1 is enabled
    if(scopesettings.ref2 && !scope_ref_is_roll(&scopesettings.ch_ref2))     //v1.00z5: not a REF of the logger roll
    {          
      display_set_fg_color(scopesettings.ch_ref2.color);
#if 0 //v1.01k1: only over its own samples, aligned by its trigger
      scope_display_channel_linear_trace(&scopesettings.ch_ref2);
#endif
      ref_draw(&scopesettings.ch_ref2, 2);     //v1.01k1
    }
    
    //Check if REF3 CH1 is enabled
    if(scopesettings.ref3 && !scope_ref_is_roll(&scopesettings.ch_ref3))     //v1.00z5: not a REF of the logger roll
    {          
      display_set_fg_color(scopesettings.ch_ref3.color);
#if 0 //v1.01k1: only over its own samples, aligned by its trigger
      scope_display_channel_linear_trace(&scopesettings.ch_ref3);
#endif
      ref_draw(&scopesettings.ch_ref3, 3);     //v1.01k1
    }
        
    //Check if REF4 CH1 is enabled
    if(scopesettings.ref4 && !scope_ref_is_roll(&scopesettings.ch_ref4))     //v1.00z5: not a REF of the logger roll
    {          
      display_set_fg_color(scopesettings.ch_ref4.color);
#if 0 //v1.01k1: only over its own samples, aligned by its trigger
      scope_display_channel_linear_trace(&scopesettings.ch_ref4);
#endif
      ref_draw(&scopesettings.ch_ref4, 4);     //v1.01k1
    }
    
    //Check if REF5 CH2 is enabled
    if(scopesettings.ref5 && !scope_ref_is_roll(&scopesettings.ch_ref5))     //v1.00z5: not a REF of the logger roll     
    {  
      //Set color trace
      display_set_fg_color(scopesettings.ch_ref5.color);
#if 0 //v1.01k1: only over its own samples, aligned by its trigger
      scope_display_channel_linear_trace(&scopesettings.ch_ref5);
#endif
      ref_draw(&scopesettings.ch_ref5, 5);     //v1.01k1
    }
    
    //Check if REF6 CH2 is enabled
    if(scopesettings.ref6 && !scope_ref_is_roll(&scopesettings.ch_ref6))     //v1.00z5: not a REF of the logger roll
    {          
      display_set_fg_color(scopesettings.ch_ref6.color);
#if 0 //v1.01k1: only over its own samples, aligned by its trigger
      scope_display_channel_linear_trace(&scopesettings.ch_ref6);
#endif
      ref_draw(&scopesettings.ch_ref6, 6);     //v1.01k1
    }
    
    //Check if REF7 CH2 is enabled
    if(scopesettings.ref7 && !scope_ref_is_roll(&scopesettings.ch_ref7))     //v1.00z5: not a REF of the logger roll
    {          
      display_set_fg_color(scopesettings.ch_ref7.color);
#if 0 //v1.01k1: only over its own samples, aligned by its trigger
      scope_display_channel_linear_trace(&scopesettings.ch_ref7);
#endif
      ref_draw(&scopesettings.ch_ref7, 7);     //v1.01k1
    }
        
    //Check if REF8 CH2 is enabled
    if(scopesettings.ref8 && !scope_ref_is_roll(&scopesettings.ch_ref8))     //v1.00z5: not a REF of the logger roll
    {          
      display_set_fg_color(scopesettings.ch_ref8.color);
#if 0 //v1.01k1: only over its own samples, aligned by its trigger
      scope_display_channel_linear_trace(&scopesettings.ch_ref8);
#endif
      ref_draw(&scopesettings.ch_ref8, 8);     //v1.01k1
    }

}


//v1.01i1: the REF slots loaded from (or saved to) their file \ref_scope\<n>.ref: only those show the file's name
static uint8 ref_named[9] = { 0 };

uint32 scope_ref_named(uint32 n)
{
  return((n >= 1) && (n <= 8) && ref_named[n]);
}

static uint32 ref_slot_of(const CHANNELSETTINGS *s)
{
  if(s == &scopesettings.ch_ref1) return(1);
  if(s == &scopesettings.ch_ref2) return(2);
  if(s == &scopesettings.ch_ref3) return(3);
  if(s == &scopesettings.ch_ref4) return(4);
  if(s == &scopesettings.ch_ref5) return(5);
  if(s == &scopesettings.ch_ref6) return(6);
  if(s == &scopesettings.ch_ref7) return(7);
  if(s == &scopesettings.ch_ref8) return(8);
  return(0);
}

void copy_ch_to_ref(CHANNELSETTINGS *dest, const CHANNELSETTINGS *src, uint32 *tracebuffer) {
    ref_named[ref_slot_of(dest)] = 0;     //v1.01i1: a copy of a channel, not the file
    int backup = dest->color;  // Záloha pôvodnej farby z cieľovej štruktúry

    memcpy(dest, src, sizeof(CHANNELSETTINGS));  // Skopíruj celé nastavenia zo zdroja
    dest->tracebuffer = (uint8 *)tracebuffer;  // Priraď nový tracebuffer
    //memcpy(dest->tracebuffer, src->tracebuffer, SAMPLE_COUNT);  // Skopíruj dáta do tracebufferu
    memcpy(dest->tracebuffer, src->tracebuffer, REF_BUFFER_BYTES);     //v1.01a1: the REF buffers hold 16380 bytes
    dest->color = backup;  // Obnov farbu

    //v1.00z5: in the logger roll the REF takes the shown columns (and is marked as a roll REF), otherwise the mark is cleared
    scope_roll_ref_copy(dest, (PCHANNELSETTINGS)src);

    //v1.01k1: the record length and the trigger index of the copied record (a roll REF has its columns in sample1)
    {
      uint32 slot = ref_slot_of(dest);

      if(slot)
      {
        ref_len[slot]  = scope_ref_is_roll(dest) ? 0 : fpgasettings.totalsamples;
        ref_trig[slot] = (uint16)disp_trigger_index;
      }
    }
}

//----------------------------------------------------------------------------------------------------------------------------------    

void display_MATHx_data(void)  //display 
{
  //Check if mathmode is enabled
  if(mathmode)
  {        
    display_set_fg_color(MATH_COLOR);
    
    math_sample=1;
#if 0     //v1.01h9
    compute_all_math_ops(channelA, channelB);
#endif
    math_compute(channelA, channelB);     //v1.01h9: in volts, drawn in the scale of source A
        
#if 0 //v1.01k1: only where both sources have samples (a REF source by its length and trigger)
    scope_display_channel_linear_trace(&scopesettings.channel1);  //vyuziva parametre ch na zobrazenie signalu math
#endif
    ref_draw_part(&scopesettings.channel1, 0, math_lo, math_hi);     //v1.01k1
    math_sample=0;
  }
     
}
          /*
            for (uint32 i = 0; i < MAX_SAMPLE_BUFFER_SIZE; i++) 
            {  
                //scopesettings.channel2.tracebuffer[i]=0;
                //scopesettings.channel2.tracebuffer[i] = ((scopesettings.channel2.tracebuffer[i]) + (channel2tracebufferAVG[i]))/2;
                //channel2tracebufferAVG[i]=scopesettings.channel2.tracebuffer[i];
              if((channalA==1)&&(channalB==1){ scopesettings.math_tracebuffer[i] = ((scopesettings.channel1.tracebuffer[i]) + (scopesettings.channel2.tracebuffer[i]-128)); }
                
            }
            //memcpy(settings->ref_tracebuffer, (scopesettings.channel1.tracebuffer+scopesettings.channel2.tracebuffer), MAX_SAMPLE_BUFFER_SIZE);
           */

//----------------------------------------------------------------------------------------------------------------------------------   

#if 0     //v1.01h9: codes of both sources added as they are: int8 is unsigned here (A + B / A - B wrapped over 0 / 255,
          //A * B and A / B with A not centred and an unsigned divisor), no V/div, probe, calibration or DC offset of the
          //sources, and drawn with the settings of CH1 (incl. its DC offset). Now math_compute below.
void compute_all_math_ops(int channelA, int channelB) 
{
    int8 result = 0;
    uint8* A = get_channel_data(channelA);
    uint8* B = get_channel_data(channelB);

    if (!A || !B) return;  // Ošetrenie neplatného vstupu

    for (int i = 0; i < SAMPLE_COUNT; i++) 
    {
        int8 a = A[i];
        int8 b = B[i]-128;
        
        if (mathmode==1) result = a + b;
        if (mathmode==2) result = a - b;
        if (mathmode==3) result = (a * b);// /100
        if (mathmode==4) result = (b != 0) ? a / b : 0;
        
        scopesettings.math_tracebuffer[i] = result;
    }
}
#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01h9: Math in volts. Each source (CH1, CH2, REF1, REF2) is turned into its trace height above its own zero line in
//1/16 pixel exactly as its trace is drawn (code - 128 with the 12 bit rest, input_calibration, the volt/div scaling,
//the DC offset shift incl. invert), and its volts per pixel come from volt_calc_data (volt/div and probe). The result is
//drawn in the scale and at the zero line (trace position) of source A:
//  A + B, A - B: volts, B converted into the volts per pixel of A
//  A * B: (A in divisions) x (B in divisions), one division per div^2
//  A / B: (A in divisions) / (B in divisions), B within half a pixel of 0 gives the screen edge
//Everything in int32 / int64, clipped only when drawn (math_y_sample).

#define MATH_PX_PER_DIV     50          //400 pixels = 8 divisions
#define MATH_PX16_MAX       32767

static int16            math_px16[MAX_SAMPLE_BUFFER_SIZE];     //result height above the zero line of A, 1/16 pixel
static PCHANNELSETTINGS math_src_a = 0;

//The settings of a math source (as get_channel_data numbers them)
static PCHANNELSETTINGS math_source_settings(int channel)
{
  switch(channel)
  {
    case 0:  return(&scopesettings.channel1);
    case 1:  return(&scopesettings.channel2);
    case 2:  return(&scopesettings.ch_ref1);
    case 3:  return(&scopesettings.ch_ref2);
    default: return(0);
  }
}

//Volts per pixel of a source in 10 uV (volt_calc_data: scale 3 = 10 uV, scale 4 = 10 mV units)
static int64 math_upp(PCHANNELSETTINGS s)
{
  uint32 m = (s->magnification < 7) ? s->magnification : 1;
  uint32 d = (s->displayvoltperdiv < 7) ? s->displayvoltperdiv : 6;
  const VOLTCALCDATA *v = &volt_calc_data[m][d];
  int64 u = v->mul_factor;

  if(v->volt_scale >= 4)
    u *= 1000;

  return((u > 0) ? u : 1);
}

//The scale factor code (1/16) -> height (1/16 pixel) of a source in Q(VOLTAGE_SHIFTER + 8)
static int64 math_scale_q(PCHANNELSETTINGS s)
{
  int64 q = (int64)s->input_calibration[s->samplevoltperdiv] << 8;

  if(s->displayvoltperdiv != s->samplevoltperdiv)
    q = (q * vertical_scaling_factors[s->displayvoltperdiv][s->samplevoltperdiv]) / 10000;

  return(q);
}

static int32 math_clip16(int64 v)
{
  if(v > MATH_PX16_MAX)
    return(MATH_PX16_MAX);

  if(v < -MATH_PX16_MAX)
    return(-MATH_PX16_MAX);

  return((int32)v);
}

void math_compute(int channelA, int channelB)
{
  PCHANNELSETTINGS sa = math_source_settings(channelA);
  PCHANNELSETTINGS sb = math_source_settings(channelB);
  uint8 *a = get_channel_data(channelA);
  uint8 *b = get_channel_data(channelB);
  sint8 *fa, *fb;
  int64  qa, qb, rat, pa, pb, r;
  int32  sha, shb, n, i;
  int32  offa, offb;     //v1.01k1

  math_src_a = sa;

  if(!sa || !sb || !a || !b)
  {
    memset(math_px16, 0, sizeof(math_px16));
    math_lo = 0;     //v1.01k1
    math_hi = MAX_SAMPLE_BUFFER_SIZE;
    return;
  }

  fa  = acal_frac_for(sa);
  fb  = acal_frac_for(sb);
  qa  = math_scale_q(sa);
  qb  = math_scale_q(sb);
  sha = channel_dc_shift_px(sa) << 4;
  shb = channel_dc_shift_px(sb) << 4;

  //B's pixels in A's pixels (Q16): volts per pixel of B / volts per pixel of A
  rat = (math_upp(sb) << 16) / math_upp(sa);

  n = (int32)fpgasettings.totalsamples;

  if((n <= 0) || (n > MAX_SAMPLE_BUFFER_SIZE))
    n = MAX_SAMPLE_BUFFER_SIZE;

  //v1.01k1: a REF source counts only over its own samples, its trigger index on the live one (live index i = buffer
  //index i + off); the result exists where both sources have samples (math_lo .. math_hi - 1)
  {
    int32 lo = 0, hi = n, k;

    offa = (channelA >= 2) ? ref_offset(channelA - 1) : 0;
    offb = (channelB >= 2) ? ref_offset(channelB - 1) : 0;

    if((channelA >= 2) && ref_len[channelA - 1])
    {
      if(offa > lo) lo = offa;
      k = offa + ref_len[channelA - 1];
      if(k < hi) hi = k;
    }

    if((channelB >= 2) && ref_len[channelB - 1])
    {
      if(offb > lo) lo = offb;
      k = offb + ref_len[channelB - 1];
      if(k < hi) hi = k;
    }

    if(hi < lo)
      hi = lo;

    math_lo = lo;
    math_hi = hi;
  }

  for(i = 0; i < math_lo; i++)
    math_px16[i] = 0;

#if 0 //v1.01k1: from math_lo to math_hi, a REF source with its offset
  for(i = 0; i < n; i++)
  {
    pa = (((((int64)a[i] - 128) << 4) + (fa ? fa[i] : 0)) * qa >> (VOLTAGE_SHIFTER + 8)) + sha;
    pb = (((((int64)b[i] - 128) << 4) + (fb ? fb[i] : 0)) * qb >> (VOLTAGE_SHIFTER + 8)) + shb;
#endif
  for(i = math_lo; i < math_hi; i++)
  {
    pa = (((((int64)a[i - offa] - 128) << 4) + (fa ? fa[i - offa] : 0)) * qa >> (VOLTAGE_SHIFTER + 8)) + sha;
    pb = (((((int64)b[i - offb] - 128) << 4) + (fb ? fb[i - offb] : 0)) * qb >> (VOLTAGE_SHIFTER + 8)) + shb;

    switch(mathmode)
    {
      case 1:  r = pa + ((pb * rat) >> 16); break;
      case 2:  r = pa - ((pb * rat) >> 16); break;

      //(pa / 16 / 50) x (pb / 16 / 50) divisions, x 50 x 16 for 1/16 pixel
      case 3:  r = (pa * pb) / (16 * MATH_PX_PER_DIV); break;

      //(pa / pb) divisions
      case 4:
        if((pb > -8) && (pb < 8))
          r = (pa >= 0) ? MATH_PX16_MAX : -MATH_PX16_MAX;
        else
          r = (pa * 16 * MATH_PX_PER_DIV) / pb;
        break;

      default: r = 0; break;
    }

    math_px16[i] = (int16)math_clip16(r);
  }

  for(; i < MAX_SAMPLE_BUFFER_SIZE; i++)
    math_px16[i] = 0;
}

//The screen y of a math sample (as scope_get_y_sample), and in 1/16 pixel (as scope_get_y_sample16)
int32 math_y_sample16(int32 index)
{
  int32 y = (math_src_a ? ((int32)math_src_a->traceposition << 4) : (200 << 4)) + math_px16[index];

  if(y < 0)
    y = 0;

  if(y > (399 << 4))
    y = 399 << 4;

  return((448 << 4) - y);
}

int32 math_y_sample(int32 index)
{
  return((math_y_sample16(index) + 8) >> 4);
}

uint8* get_channel_data(int channel) 
{
    switch (channel) {
        case 0: return (uint8 *)channel1tracebuffer;
        case 1: return (uint8 *)channel2tracebuffer;
        case 2: return (uint8 *)ref1_tracebuffer;
        case 3: return (uint8 *)ref2_tracebuffer;
        default: return NULL;
    }
}

//----------------------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------
void scope_load_ALLREF_file(void)
{
  //v1.00y3: \refforms\ is \ref_scope\ now
  scope_ref_folder_fix();

  //Load ref waveforms on startup
  if( scopesettings.ref_on_startup )
  {
    //Load data from file x.ref to buffer refx (1-4)
    scope_load_REFx_item_file(1);
    scope_load_REFx_item_file(2);
    scope_load_REFx_item_file(3);
    scope_load_REFx_item_file(4);

    //Load data from file x.ref to buffer refx (5-8)
    scope_load_REFx_item_file(5);
    scope_load_REFx_item_file(6);
    scope_load_REFx_item_file(7);
    scope_load_REFx_item_file(8);

    //v1.00z7: and the REFs of the roll set from \ref_roll\ (only the files there)
    scope_refset_load_roll_files();
  }
  
  //Disable view ref waveforms
  //if( scopesettings.ref_on_startup ) { scopesettings.ch_ref1.enable = 1; scopesettings.ch_ref2.enable = 1; scopesettings.ch_ref3.enable = 1; scopesettings.ch_ref4.enable = 1;
  //                                     scopesettings.ch_ref5.enable = 1; scopesettings.ch_ref6.enable = 1; scopesettings.ch_ref7.enable = 1; scopesettings.ch_ref8.enable = 1; }
  //else 
  // if( !scopesettings.ref_on_startup )    { scopesettings.ch_ref1.enable = 0; scopesettings.ch_ref2.enable = 0; scopesettings.ch_ref3.enable = 0; scopesettings.ch_ref4.enable = 0;
  //       scopesettings.ch_ref5.enable = 0; scopesettings.ch_ref6.enable = 0; scopesettings.ch_ref7.enable = 0; scopesettings.ch_ref8.enable = 0; }
}
//----------------------------------------------------------------------------------------------------------------------------------

static void ref_load_item_file(uint8 number)
{
  //Point to the file numbers
  //uint16 *fnptr = (uint16 *)viewfilenumberdata;

  uint32 result;

  //v1.00y3: \refforms\ is \ref_scope\ now
  scope_ref_folder_fix();

  //Switch to the given type
  viewtype = VIEW_TYPE_REF;

  scope_print_file_name(number);
  
  //Copy the filename to thumbnail filename
  //Might need a re write of the message setup
  strcpy( viewthumbnaildata[0].filename, viewfilename); 

  //Try to open the file for reading
  result = f_open(&viewfp, viewfilename, FA_READ);

  //Check if file opened ok
  if(result == FR_OK)
  {
    //Checks on correct number of bytes read might be needed
    //Load the setup data to the file setup data buffer
    if((result = f_read(&viewfp, (uint8 *)viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
    //if((result = f_read(&viewfp, &scopesettings.ch_ref1, sizeof(CHANNELSETTINGS), 0)) == FR_OK)  
      
    {
      //Copy the loaded data to the settings
      scope_restore_setup_from_REFx_file(number);

      //Check if the version of the file is wrong
      if(viewfilesetupdata[1] != WAVEFORM_FILE_VERSION)
      {
        //No need to load the rest of the data
        result = WAVEFORM_FILE_ERROR;

        //Show the user the file is not correct
        scope_display_file_status_message(MESSAGE_WAV_VERSION_MISMATCH, 0);
      }
      else
      {
      //------------------------------------------------------------------------ 
        if(number == 1)
        {
          //Load the channel 1 sample data      
          if((result = f_read(&viewfp, (uint8 *)ref1_tracebuffer, REF_BUFFER_BYTES, 0)) == FR_OK)
          {
            //Load the channel 2 sample data
            //if((result = f_read(&viewfp, (uint8 *)channel2_ref1_tracebuffer, 3000, 0)) == FR_OK);   
          } 
        }
        else if(number == 2)
        {
          //Load the channel 1 sample data      
          if((result = f_read(&viewfp, (uint8 *)ref2_tracebuffer, REF_BUFFER_BYTES, 0)) == FR_OK)
          {
            //Load the channel 2 sample data
            //if((result = f_read(&viewfp, (uint8 *)channel2_ref2_tracebuffer, 3000, 0)) == FR_OK);   
          } 
        }        
        else if(number == 3)
        {
          //Load the channel 1 sample data      
          if((result = f_read(&viewfp, (uint8 *)ref3_tracebuffer, REF_BUFFER_BYTES, 0)) == FR_OK)
          {
            //Load the channel 2 sample data
            //if((result = f_read(&viewfp, (uint8 *)channel2_ref3_tracebuffer, 3000, 0)) == FR_OK);   
          } 
        }        
        else if(number == 4)
        {
          //Load the channel 1 sample data      
          if((result = f_read(&viewfp, (uint8 *)ref4_tracebuffer, REF_BUFFER_BYTES, 0)) == FR_OK)
          {
            //Load the channel 2 sample data
            //if((result = f_read(&viewfp, (uint8 *)channel2_ref4_tracebuffer, 3000, 0)) == FR_OK);   
          } 
        }
        if(number == 5)
        {
          //Load the channel 1 sample data      
          if((result = f_read(&viewfp, (uint8 *)ref5_tracebuffer, REF_BUFFER_BYTES, 0)) == FR_OK)
          {
            //Load the channel 2 sample data
            //if((result = f_read(&viewfp, (uint8 *)channel2_ref1_tracebuffer, 3000, 0)) == FR_OK);   
          } 
        }
        else if(number == 6)
        {
          //Load the channel 1 sample data      
          if((result = f_read(&viewfp, (uint8 *)ref6_tracebuffer, REF_BUFFER_BYTES, 0)) == FR_OK)
          {
            //Load the channel 2 sample data
            //if((result = f_read(&viewfp, (uint8 *)channel2_ref2_tracebuffer, 3000, 0)) == FR_OK);   
          } 
        }        
        else if(number == 7)
        {
          //Load the channel 1 sample data      
          if((result = f_read(&viewfp, (uint8 *)ref7_tracebuffer, REF_BUFFER_BYTES, 0)) == FR_OK)
          {
            //Load the channel 2 sample data
            //if((result = f_read(&viewfp, (uint8 *)channel2_ref3_tracebuffer, 3000, 0)) == FR_OK);   
          } 
        }        
        else if(number == 8)
        {
          //Load the channel 1 sample data      
          if((result = f_read(&viewfp, (uint8 *)ref8_tracebuffer, REF_BUFFER_BYTES, 0)) == FR_OK)
          {
            //Load the channel 2 sample data
            //if((result = f_read(&viewfp, (uint8 *)channel2_ref4_tracebuffer, 3000, 0)) == FR_OK);   
          } 
        }         
      //------------------------------------------------------------------------      
      }
    }
    
    /*
     
                 //Do a check on file validity
            if(!(result = scope_check_waveform_file())) { } else
            {
              //Checksum error so signal that to the user
              result = WAVEFORM_FILE_ERROR;

              //Show the user the file is not correct
              scope_display_file_status_message(MESSAGE_WAV_CHECKSUM_ERROR, 0);
            }
     */

    //Done with the file so close it
    f_close(&viewfp);

    //v1.01i1: the slot shows the name of its file (not for the logger roll REFs in \ref_roll)
    if((number >= 1) && (number <= 8))
      ref_named[number] = ((result == FR_OK) && !view_ref_roll) ? 1 : 0;

    scope_ref_names_invalidate();

    //Check if one of the reads failed
    if((result != FR_OK) && (result != WAVEFORM_FILE_ERROR))
    {
      //Signal unable to write to the file
      scope_display_file_status_message(MESSAGE_FILE_READ_FAILED, 0);
    }
  }
  else
  {
    //Signal unable to open the file
    scope_display_file_status_message(MESSAGE_FILE_OPEN_FAILED, 0);
  }
/*
  //Check if all went well
  if(result == FR_OK)
  {
    //Tell it to the caller
    return(VIEW_TRACE_LOAD_OK);
  }
*/
  //return(VIEW_TRACE_LOAD_ERROR);
  //return(VIEW_TRACE_LOAD_OK);
}

//v1.00z6: in the logger roll the REF files are in the folder ref_roll (view_ref_roll, scope_functions.c), else in ref_scope
void scope_load_REFx_item_file(uint8 number)
{
  view_ref_roll = (scope_roll_ui() || view_ref_roll_force) ? 1 : 0;     //v1.00z7: force for the startup load
  ref_load_item_file(number);
  view_ref_roll = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------

static void ref_save_item_file(uint8 number)
{
  //uint32  newnumber;
  uint32  result;
  //uint16 *fnptr;
  //uint16 *eptr;

  //v1.00y3: \refforms\ is \ref_scope\ now
  scope_ref_folder_fix();

  //Switch to the given type
  viewtype = VIEW_TYPE_REF;

  //Load the thumbnail file for this type. Needed for finding the file name and to add the thumbnail
  if(scope_load_thumbnail_file() != 0)
  {
    //Loading the thumbnail file failed so no sense in going on
    return;
  }


  //Setup the filename for in the thumbnail
  scope_print_file_name(number);

  
  //Check if ref buffer is no empty
  if(1)
  {
    //Show the user there is no more room for a new item
   // scope_display_file_status_message(MESSAGE_REF_BUFF_EMPTY_ERROR, 0);
    
    //No sense to continue
   // return;
  }

  //Copy the filename to thumbnail filename
  //Might need a re write of the message setup
  strcpy( viewthumbnaildata[0].filename, viewfilename); 
  
  //Open the new file. On failure signal this and quit
  result = f_open(&viewfp, viewfilename, FA_CREATE_ALWAYS | FA_WRITE);
  
  //Check if file created without problems
  if(result == FR_OK)
  {
    //For the waveform the setup and the waveform data needs to be written
    //Save the settings for the trace portion of the data and write them to the file
    scope_prepare_setup_for_REFx_file(number);
    
#if 0 //v1.01k3: the same bytes in one go (scope_fast_write)
    if(number == 1)
    { 
      //Write the setup data to the file
      if((result = f_write(&viewfp, viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
        //if((result = f_write(&viewfp, &scopesettings.ch_ref1, sizeof(CHANNELSETTINGS), 0)) == FR_OK)
      {
        //Write the trace data to the file
        //Save the channel 1 raw sample data
        if((result = f_write(&viewfp, (uint8 *)ref1_tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)
        {
          //Save the channel 2 raw sample data
          //result = f_write(&viewfp, (uint8 *)channel2_ref1_tracebuffer, 3000, 0); 
        }
      }
    }
    
    else if(number == 2)
    { 
      //Write the setup data to the file
      if((result = f_write(&viewfp, viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
      {
        //Write the trace data to the file
        //Save the channel 1 raw sample data
        if((result = f_write(&viewfp, (uint8 *)ref2_tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)
        {
          //Save the channel 2 raw sample data
          //result = f_write(&viewfp, (uint8 *)channel2_ref2_tracebuffer, 3000, 0);
        }
      }
    }
    
    else if(number == 3)
    { 
      //Write the setup data to the file
      if((result = f_write(&viewfp, viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
      {
        //Write the trace data to the file
        //Save the channel 1 raw sample data
        if((result = f_write(&viewfp, (uint8 *)ref3_tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)
        {
          //Save the channel 2 raw sample data
          //result = f_write(&viewfp, (uint8 *)channel2_ref3_tracebuffer, 3000, 0);
        }
      }
    }
    
    else if(number == 4)
    { 
      //Write the setup data to the file
      if((result = f_write(&viewfp, viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
      {
        //Write the trace data to the file
        //Save the channel 1 raw sample data
        if((result = f_write(&viewfp, (uint8 *)ref4_tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)
        {
          //Save the channel 2 raw sample data
          //result = f_write(&viewfp, (uint8 *)channel2_ref4_tracebuffer, 3000, 0);
        }
      }
    }
    else if(number == 5)
    { 
      //Write the setup data to the file
      if((result = f_write(&viewfp, viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
      {
        //Write the trace data to the file
        //Save the channel 1 raw sample data
        if((result = f_write(&viewfp, (uint8 *)ref5_tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)
        {
          //Save the channel 2 raw sample data
          //result = f_write(&viewfp, (uint8 *)channel2_ref4_tracebuffer, 3000, 0);
        }
      }
    }
    else if(number == 6)
    { 
      //Write the setup data to the file
      if((result = f_write(&viewfp, viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
      {
        //Write the trace data to the file
        //Save the channel 1 raw sample data
        if((result = f_write(&viewfp, (uint8 *)ref6_tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)
        {
          //Save the channel 2 raw sample data
          //result = f_write(&viewfp, (uint8 *)channel2_ref4_tracebuffer, 3000, 0);
        }
      }
    }
    else if(number == 7)
    { 
      //Write the setup data to the file
      if((result = f_write(&viewfp, viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
      {
        //Write the trace data to the file
        //Save the channel 1 raw sample data
        if((result = f_write(&viewfp, (uint8 *)ref7_tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)
        {
          //Save the channel 2 raw sample data
          //result = f_write(&viewfp, (uint8 *)channel2_ref4_tracebuffer, 3000, 0);
        }
      }
    }
    else if(number == 8)
    { 
      //Write the setup data to the file
      if((result = f_write(&viewfp, viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
      {
        //Write the trace data to the file
        //Save the channel 1 raw sample data
        if((result = f_write(&viewfp, (uint8 *)ref8_tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)
        {
          //Save the channel 2 raw sample data
          //result = f_write(&viewfp, (uint8 *)channel2_ref4_tracebuffer, 3000, 0);
        }
      }
    }
#endif
    //v1.01k3: setup and the REF samples (SAMPLE_COUNT bytes, as before) in one contiguous piece
    {
      static uint32 * const refbuf[9] = { 0, ref1_tracebuffer, ref2_tracebuffer, ref3_tracebuffer, ref4_tracebuffer,
                                          ref5_tracebuffer, ref6_tracebuffer, ref7_tracebuffer, ref8_tracebuffer };

      if((number >= 1) && (number <= 8))
      {
        SCOPE_FWSEG sg[2] = { { (const uint8 *)viewfilesetupdata, sizeof(viewfilesetupdata) },
                              { (const uint8 *)refbuf[number], SAMPLE_COUNT } };

        result = scope_fast_write(&viewfp, sg, 2, 0, 0);
      }
    }
    
    //Close the file
    f_close(&viewfp);

    //Check if all went well
    if(result == FR_OK)
    {
      //v1.01i1: new content in the file: its old name goes, the slot is the file now
      if(!view_ref_roll && (number >= 1) && (number <= 8))
      {
        scope_name_change(VIEW_TYPE_REF, number, "");
        ref_named[number] = 1;
      }

      //Show the saved successful message
      scope_display_file_status_message(MESSAGE_SAVE_SUCCESSFUL, 0);
    }
    else
    {
      //Signal unable to write to the file
      scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);
    }
  }
  else
  {
    //Signal unable to create the file
    scope_display_file_status_message(MESSAGE_FILE_CREATE_FAILED, 0);
  }

}

//v1.00z6: in the logger roll the REF files are in the folder ref_roll (view_ref_roll, scope_functions.c), else in ref_scope
void scope_save_REFx_item_file(uint8 number)
{
  view_ref_roll = scope_roll_ui() ? 1 : 0;
  ref_save_item_file(number);
  view_ref_roll = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_restore_setup_from_REFx_file(uint8 number)
{
  PCHANNELSETTINGS settings;
  
  //uint32 *ptr = viewfilesetupdata;
  uint32 index = 0;
    
  
  settings = &scopesettings.channel1;
  
  switch (number)
  {
    case 1: settings = &scopesettings.ch_ref1; break;
    case 2: settings = &scopesettings.ch_ref2; break;
    case 3: settings = &scopesettings.ch_ref3; break;
    case 4: settings = &scopesettings.ch_ref4; break;
    case 5: settings = &scopesettings.ch_ref5; break;
    case 6: settings = &scopesettings.ch_ref6; break;
    case 7: settings = &scopesettings.ch_ref7; break;
    case 8: settings = &scopesettings.ch_ref8; break;
    default: break;
  }
  
  //Leave space for file version and checksum data  21
  index = CHANNEL1_SETTING_OFFSET;
  
#if 0 //v1.01k1: the file's buffer and point pointers and colour replaced the slot's own (they are addresses of the
      //firmware that saved the file: another version drew from the wrong memory and wrote its points over other data)
 memcpy(settings, (uint8 *)&viewfilesetupdata[index], sizeof(CHANNELSETTINGS));
#endif
  //v1.01k1: the settings of the file, the slot keeps its buffers and its colour
  {
    uint8          *tb = settings->tracebuffer;
    PDISPLAYPOINTS  tp = settings->tracepoints;
    uint32          cl = settings->color;

    memcpy(settings, (uint8 *)&viewfilesetupdata[index], sizeof(CHANNELSETTINGS));

    settings->tracebuffer = tb;
    settings->tracepoints = tp;
    settings->color       = cl;
  }

  //v1.01k1: the record length and the trigger index of the REF (0 = an older file: drawn as before)
  if((number >= 1) && (number <= 8))
  {
    uint32 *ptr = viewfilesetupdata;

    if((ptr[REF_SAMPLES_MAGIC_OFFSET] == REF_SAMPLES_MAGIC) && (ptr[REF_SAMPLES_COUNT_OFFSET] >= 2) &&
       (ptr[REF_SAMPLES_COUNT_OFFSET] <= SAMPLE_COUNT) && (ptr[REF_SAMPLES_TRIG_OFFSET] < ptr[REF_SAMPLES_COUNT_OFFSET]) &&
       !scope_ref_is_roll(settings))
    {
      ref_len[number]  = (uint16)ptr[REF_SAMPLES_COUNT_OFFSET];
      ref_trig[number] = (uint16)ptr[REF_SAMPLES_TRIG_OFFSET];
    }
    else
    {
      ref_len[number]  = 0;
      ref_trig[number] = 0;
    }
  }

  
  /*
  //Leave some space for other cursor settings changes  26
  index = MEASUREMENT_SETTING_OFFSET;
  
  //Copy measurements HIDE states
  scopesettings.hide_values_CH1 = ptr[index++];
  scopesettings.hide_values_CH2 = ptr[index++];
  
  //Copy the measurements enable states
  for(channel=0;channel<2;channel++)
  {
    //12 measurements per channel
    for(measurement=0;measurement<12;measurement++)
    {
      //Copy the current measurement state and point to the next one
      scopesettings.measuresstate[channel][measurement] = ptr[index++];
    }
  }
  */
  
}

//----------------------------------------------------------------------------------------------------------------------------------

//These functions are for handling the settings to and from file
void scope_prepare_setup_for_REFx_file(uint8 number)
{
  PCHANNELSETTINGS settings;

  uint32 *ptr = viewfilesetupdata;
  uint32 index = 0;
  uint32 checksum = 0;
  
  settings = &scopesettings.channel1;
  
  switch (number)
  {
    case 1: settings = &scopesettings.ch_ref1; break;
    case 2: settings = &scopesettings.ch_ref2; break;
    case 3: settings = &scopesettings.ch_ref3; break;
    case 4: settings = &scopesettings.ch_ref4; break;
    case 5: settings = &scopesettings.ch_ref5; break;
    case 6: settings = &scopesettings.ch_ref6; break;
    case 7: settings = &scopesettings.ch_ref7; break;
    case 8: settings = &scopesettings.ch_ref8; break;
    default: break;
  }

  //Best to clear the buffer first since not all bytes are used for settings
  memset((uint8 *)viewfilesetupdata, 0, sizeof(viewfilesetupdata));

  //Put in a version number for the waveform view file
  ptr[1] = WAVEFORM_FILE_VERSION;
  
  //Put in a firmware version for the waveform view file
  memcpy(&ptr[2], VERSION_STRING, 7);

  //v1.01k1: the REF's record length and trigger index (words 4..6 were 0; older firmware does not read them)
  if((number >= 1) && (number <= 8) && ref_len[number])
  {
    ptr[REF_SAMPLES_MAGIC_OFFSET] = REF_SAMPLES_MAGIC;
    ptr[REF_SAMPLES_COUNT_OFFSET] = ref_len[number];
    ptr[REF_SAMPLES_TRIG_OFFSET]  = ref_trig[number];
  }
  
  //Leave space for file version and checksum data  21
  index = CHANNEL1_SETTING_OFFSET;
  
  //memcpy(&viewfilesetupdata+index, &scopesettings.ch_ref3, sizeof(CHANNELSETTINGS));
  //memcpy((uint8 *)&ptr[index], &scopesettings.ch_ref1, sizeof(CHANNELSETTINGS));
  memcpy((uint8 *)&ptr[index], settings, sizeof(CHANNELSETTINGS));

  
  /*
  //Copy the needed channel 1 settings and measurements 
  ptr[index++] = settings->enable;
  ptr[index++] = settings->displayvoltperdiv;
  ptr[index++] = settings->samplevoltperdiv;
  ptr[index++] = settings->fftenable;
  ptr[index++] = settings->coupling;
  ptr[index++] = settings->magnification;
  ptr[index++] = settings->V_A;
  ptr[index++] = settings->traceposition;
  ptr[index++] = settings->min;
  ptr[index++] = settings->max;
  ptr[index++] = settings->average;
  ptr[index++] = settings->rms;
  ptr[index++] = settings->center;
  ptr[index++] = settings->peakpeak;
  ptr[index++] = settings->frequencyvalid;
  ptr[index++] = settings->frequency;
  ptr[index++] = settings->lowtime;
  ptr[index++] = settings->hightime;
  ptr[index++] = settings->periodtime;
  ptr[index++] = settings->dcoffset;
  ptr[index++] = settings->invert;
  */
  /*
  //Leave some space for trigger information changes    11
  index = TRIGGER_SETTING_OFFSET;
  
  //Copy the needed scope trigger settings      
  ptr[index++] = scopesettings.timeperdiv;
  ptr[index++] = scopesettings.samplerate;
  ptr[index++] = scopesettings.triggermode;
  ptr[index++] = scopesettings.triggeredge;
  ptr[index++] = scopesettings.triggerchannel;
  ptr[index++] = scopesettings.triggerlevel;
  //ptr[index++] = scopesettings.triggerhorizontalposition;
  
  ptr[index++] = scopesettings.triggerhorizontalposition>>16;         //int32 !!!
  ptr[index++] = scopesettings.triggerhorizontalposition & 0xFFFF;    //int32 !!!
  
  ptr[index++] = scopesettings.triggerverticalposition;
  ptr[index++] = disp_have_trigger;
  ptr[index++] = disp_trigger_index;

  //Leave some space for other scope settings changes   10
  index = OTHER_SETTING_OFFSET;
  
  //Copy the needed other scope settings        
  ptr[index++] = scopesettings.movespeed;
  ptr[index++] = scopesettings.rightmenustate;
  ptr[index++] = scopesettings.screenbrightness;
  ptr[index++] = scopesettings.gridbrightness;
  ptr[index++] = scopesettings.alwaystrigger50;
  ptr[index++] = scopesettings.xymodedisplay;
  ptr[index++] = scopesettings.confirmationmode;
  ptr[index++] = scopesettings.long_mode;
  ptr[index++] = scopesettings.average_mode; 
  ptr[index++] = scopesettings.long_memory;

  //Leave some space for other cursor settings changes  6
  index = CURSOR_SETTING_OFFSET;
  
  //Copy the cursor settings                    
  ptr[index++] = scopesettings.timecursorsenable;
  ptr[index++] = scopesettings.voltcursorsenable;
  ptr[index++] = scopesettings.timecursor1position;
  ptr[index++] = scopesettings.timecursor2position;
  ptr[index++] = scopesettings.voltcursor1position;
  ptr[index++] = scopesettings.voltcursor2position;
  ptr[index++] = scopesettings.lockcursors; //lock move cursors
  */
  /*
  index = MEASUREMENT_SETTING_OFFSET;
  
  //Copy measurements HIDE states
  ptr[index++] = scopesettings.hide_values_CH1;
  ptr[index++] = scopesettings.hide_values_CH2;
  
  //Copy the measurements enable states
  for(channel=0;channel<2;channel++)
  {
    //12 measurements per channel
    for(measurement=0;measurement<12;measurement++)
    {
      //Copy the current measurement state and point to the next one
       ptr[index++] = scopesettings.measuresstate[channel][measurement];
    }
  }
  */

  
  //Calculate a checksum over the settings data
  for(index=1;index<VIEW_NUMBER_OF_SETTINGS;index++)
  //  for(index=1;index<24;index++)
  {
    checksum += ptr[index];
  }
  
  //Add the sample data too
  for(index=0;index<750;index++)
  {
    if(number == 1)
    { 
      //Add both the channels
      checksum += ref1_tracebuffer[index];
      //checksum += channel2_ref1_tracebuffer[index];
    }
    else if(number == 2)
    { 
      //Add both the channels
      checksum += ref2_tracebuffer[index];
      //checksum += channel2_ref2_tracebuffer[index];
    }
    else if(number == 3)
    { 
      //Add both the channels
      checksum += ref3_tracebuffer[index];
      //checksum += channel2_ref3_tracebuffer[index];
    }
    else if(number == 4)
    { 
      //Add both the channels
      checksum += ref4_tracebuffer[index];
      //checksum += channel2_ref4_tracebuffer[index];
    }
    else if(number == 5)
    { 
      //Add both the channels
      checksum += ref5_tracebuffer[index];
      //checksum += channel2_ref4_tracebuffer[index];
    }
    else if(number == 6)
    { 
      //Add both the channels
      checksum += ref6_tracebuffer[index];
      //checksum += channel2_ref4_tracebuffer[index];
    }
    else if(number == 7)
    { 
      //Add both the channels
      checksum += ref7_tracebuffer[index];
      //checksum += channel2_ref4_tracebuffer[index];
    }
    else if(number == 8)
    { 
      //Add both the channels
      checksum += ref8_tracebuffer[index];
      //checksum += channel2_ref4_tracebuffer[index];
    }
  }

  //Store the checksum at the beginning of the file
  ptr[0] = checksum;
  
  //Restore settings pointer
  //settings = backup;

}

//----------------------------------------------------------------------------------------------------------------------------------

//==================================================================================================================================
//v1.00y3: reference curves of the frequency response and the spectrum views. The views give their data handling as
//VIEWREFOPS, this panel is shared: 5 rows of 40 px buttons in the place of the scope's REF menu, columns REF n
//(show / hide, filled with the slot's color when shown, grey text when the slot is empty), Copy (the live curve to the
//slot), Save (slot to \ref_xxx\refN.ext) and Load (file to the slot); the last row Clear all, Save all, Load all. A touch
//outside the panel closes it.

const uint32 view_ref_colors[VIEW_REF_SLOTS] = { 0x00FFA500, 0x0080FF80, 0x00C080FF, 0x00FFFF80 };

#define VR_W        277
#define VR_H        236
#define VR_Y        CH_REF_MENU_YPOS
#define VR_BTN_W    60
#define VR_BTN_H    40
#define VR_COL_DX   68
#define VR_ROW_DY   46

//"\ref_bode\ref1.bod"
void view_ref_file_name(char *name, const VIEWREFOPS *ops, int i)
{
  const char *s;
  char *p = name;

  for(s = ops->folder; *s; s++)
    *p++ = *s;

  *p++ = '\\';
  *p++ = 'r';
  *p++ = 'e';
  *p++ = 'f';
  *p++ = '1' + i;

  for(s = ops->ext; *s; s++)
    *p++ = *s;

  *p = 0;
}

static void view_ref_button(uint32 xpos, int col, int row, const char *text, uint32 fill, uint32 textcolor)
{
  uint32 x = xpos + 6 + (col * VR_COL_DX);
  uint32 y = VR_Y + 6 + (row * VR_ROW_DY);

  display_set_fg_color(fill);
  display_fill_rounded_rect(x, y, VR_BTN_W, VR_BTN_H, 3);
  display_set_fg_color(GREY_COLOR);
  display_draw_rounded_rect(x, y, VR_BTN_W, VR_BTN_H, 3);

  uint32 n = 0;

  //(no strlen in this build)
  while(text[n])
    n++;

  display_set_font(&font_3);
  display_set_fg_color(textcolor);
  display_text(x + ((VR_BTN_W - (n * 7)) / 2), y + 13, (int8 *)text);
}

static void view_ref_draw(uint32 xpos, const VIEWREFOPS *ops, int pcol, int prow)
{
  static const char *names[VIEW_REF_SLOTS] = { "REF 1", "REF 2", "REF 3", "REF 4" };
  static const char *acts[3] = { "Copy", "Save", "Load" };
  static const char *alls[3] = { "Clear", "Save all", "Load all" };
  int i, c;

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(xpos, VR_Y, VR_W, VR_H);
  display_set_fg_color(GREY_COLOR);
  display_draw_rect(xpos, VR_Y, VR_W, VR_H);

  for(i = 0; i < VIEW_REF_SLOTS; i++)
  {
    uint32 shown = ops->valid(i) && ops->shown(i);

    view_ref_button(xpos, 0, i, names[i], shown ? view_ref_colors[i] : DARKGREY_COLOR, shown ? BLACK_COLOR : ops->valid(i) ? WHITE_COLOR : 0x00707070);

    for(c = 0; c < 3; c++)
    {
      uint32 pressed = (pcol == (c + 1)) && (prow == i);
      uint32 usable  = (c != 1) || ops->valid(i);     //Save needs a curve

      view_ref_button(xpos, c + 1, i, acts[c], pressed ? GREEN_COLOR : DARKGREY_COLOR, pressed ? BLACK_COLOR : usable ? WHITE_COLOR : 0x00707070);
    }
  }

  for(c = 0; c < 3; c++)
  {
    uint32 pressed = (pcol == (c + 1)) && (prow == VIEW_REF_SLOTS);

    view_ref_button(xpos, c + 1, VIEW_REF_SLOTS, alls[c], pressed ? GREEN_COLOR : DARKGREY_COLOR, pressed ? BLACK_COLOR : WHITE_COLOR);
  }
}

static uint32 view_ref_save(const VIEWREFOPS *ops, int i)
{
  char   name[32];
  uint32 result;

  if(!ops->valid(i))
    return(FR_OK);

  //The folder when it is not there yet
  if(f_stat(ops->folder, 0) == FR_NO_FILE)
    f_mkdir(ops->folder);

  view_ref_file_name(name, ops, i);

  if((result = f_open(&viewfp, name, FA_CREATE_ALWAYS | FA_WRITE)) != FR_OK)
    return(result);

  result = ops->write(&viewfp, i);
  f_close(&viewfp);

  return(result);
}

static uint32 view_ref_load(const VIEWREFOPS *ops, int i)
{
  char   name[32];
  uint32 result;

  view_ref_file_name(name, ops, i);

  if((result = f_open(&viewfp, name, FA_READ)) != FR_OK)
    return(result);

  result = ops->read(&viewfp, i);
  f_close(&viewfp);

  return(result);
}

void view_ref_panel(uint32 xpos, const VIEWREFOPS *ops)
{
  int col, row, i;
  uint32 result;

  //The screen under the panel
  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(xpos, VR_Y, VR_W, VR_H);

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  view_ref_draw(xpos, ops, -1, -1);

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    //Outside: close
    if((xtouch < xpos) || (xtouch >= (xpos + VR_W)) || (ytouch < VR_Y) || (ytouch >= (VR_Y + VR_H)))
    {
      tp_i2c_wait_for_touch_release();
      break;
    }

    col = (xtouch - xpos - 6) / VR_COL_DX;
    row = (ytouch - VR_Y - 6) / VR_ROW_DY;

    if((col > 3) || (row > VIEW_REF_SLOTS) || (((xtouch - xpos - 6) % VR_COL_DX) > VR_BTN_W) || (((ytouch - VR_Y - 6) % VR_ROW_DY) > VR_BTN_H))
    {
      tp_i2c_wait_for_touch_release();
      continue;
    }

    //Show the press
    view_ref_draw(xpos, ops, col, row);
    tp_i2c_wait_for_touch_release();

    result = FR_OK;

    if(row < VIEW_REF_SLOTS)
    {
      switch(col)
      {
        case 0: if(ops->valid(row)) ops->toggle(row);  break;
        case 1: ops->copy(row);                        break;
        case 2: result = view_ref_save(ops, row);      break;
        case 3: result = view_ref_load(ops, row);      break;
      }
    }
    else
    {
      for(i = 0; i < VIEW_REF_SLOTS; i++)
      {
        switch(col)
        {
          case 1:
            ops->clear(i);
            break;

          case 2:
            if(result == FR_OK)
              result = view_ref_save(ops, i);
            break;

          case 3:
            //A missing file is no error for Load all, the others are still loaded
            if(view_ref_load(ops, i) == FR_DISK_ERR)
              result = FR_DISK_ERR;
            break;
        }
      }
    }

    view_ref_draw(xpos, ops, -1, -1);

    //A file that could not be written or read: the message as for the other files
    if((result != FR_OK) && (row < VIEW_REF_SLOTS))
      scope_display_file_status_message((col == 2) ? MESSAGE_FILE_CREATE_FAILED : MESSAGE_FILE_OPEN_FAILED, 0);
  }

  //Screen back
  display_set_source_buffer(displaybuffer3);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(xpos, VR_Y, VR_W, VR_H);
}

//v1.00y3: the scope's reference waveforms moved from \refforms\ to \ref_scope\ (as \pictures\ to \pic_scope\): when
//only the old folder is there it is renamed
void scope_ref_folder_fix(void)
{
  if((f_stat("\\ref_scope", 0) == FR_NO_FILE) && (f_stat("\\refforms", 0) == FR_OK))
    f_rename("\\refforms", "\\ref_scope");
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01i1: e) the names of the REF files (\ref_scope\<n>.ref, names.txt there): under REF n in the REF menu, and with
//Settings > Startup "Show REF name instead of REFn" beside the REF pointer on the scope screen. Only for a slot loaded
//from or saved to its file (a copied channel has no name).

static const char *ref_slot_name(uint32 n)
{
  if(!scope_ref_named(n))
    return(0);

  return(scope_ref_file_name(n));
}

//The REF button of the REF menu (60 x 40 at x, its text row y): "REF n", with a name "REF n" higher and the name
//(font_2, shortened) under it
void scope_ref_button_text(uint32 x, uint32 y, uint32 n)
{
  const char *name = ref_slot_name(n);
  char  t[8], s[FILE_NAME_MAX + 2];
  uint32 k, l;

  t[0] = 'R'; t[1] = 'E'; t[2] = 'F'; t[3] = ' '; t[4] = '0' + n; t[5] = 0;

  if(!name)
  {
    display_text(x, y, t);
    return;
  }

  display_text(x, y - 7, t);

  display_set_font(&font_2);

  for(l = 0; name[l] && (l < FILE_NAME_MAX); l++)
    s[l] = name[l];

  s[l] = 0;

  //Shortened to the 56 pixels of the button
  for(k = l; (k > 1) && (scope_text_width(s) > 54); k--)
    s[k - 1] = 0;

  display_text(x - 9, y + 9, s);
  display_set_font(&font_3);
}

//The name beside the REF pointer (the pointer colour is set): up to 12 characters, font_0
void scope_ref_screen_name(uint32 n, int32 ypos)
{
  const char *name;
  char  s[13];
  uint32 l;

  if(!ref_show_name || !(name = ref_slot_name(n)))
    return;

  for(l = 0; name[l] && (l < 12); l++)
    s[l] = name[l];

  s[l] = 0;

  display_set_font(&font_0);
  display_text(26, ypos, s);
}

//The setting changed: nothing to keep, the screen draws the names with the next pass
void scope_ref_names_changed(void)
{
}
