//----------------------------------------------------------------------------------------------------------------------------------
#include "types.h"
#include "menu.h"
#include "test.h"
#include "scope_functions.h"
#include "spectrum.h"
#include "bode.h"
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
#include "ref_and_math.h"
#include "PC_interface.h"     //v1.01e6: my_strcpy / my_strcat
#include "generator.h"        //v1.01f9: generator source in the settings
#include "cdc_class.h"        //v1.01f9: usb_CDC_send_text / usb_CDC_in_ep_callback (USB screen picture)
/*
//sinx
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
//endsinx
*/

//v1.00z6: REFs of the logger roll have their own folder \ref_roll\ (scope_save / load_REFx_item_file set the flag
//while the roll is on), the REFs of the normal time base stay in the folder ref_scope
uint8 view_ref_roll = 0;
uint8 view_ref_roll_force = 0;     //v1.00z7

static const PATHINFO view_ref_roll_path = { "\\ref_roll\\", 10 };

static const PATHINFO *view_path_info(void)
{
  if(((viewtype & VIEW_TYPE_MASK) == VIEW_TYPE_REF) && view_ref_roll)
    return(&view_ref_roll_path);

  return(&view_file_path[viewtype & VIEW_TYPE_MASK]);
}

static const char *view_thumbnail_name(void)
{
  if(((viewtype & VIEW_TYPE_MASK) == VIEW_TYPE_REF) && view_ref_roll)
    return("\\ref_roll\\ref_thumbnails.sys");

  return(thumbnail_file_names[viewtype & VIEW_TYPE_MASK]);
}
#include <string.h>
#include <math.h>
//----------------------------------------------------------------------------------------------------------------------------------

//void scope_adjust_timebase(void)
void scope_adjust_timebase_and_voltdiv (void)
{
  uint8 min;
  uint8 max;
    
  //Check if touch within the trace display region
  if((previousxtouch > 2) && (previousxtouch < 720) && (previousytouch > 50) && (previousytouch < 470))
  {  
    if ((scopesettings.long_mode) && (scopesettings.waveviewmode)) {min = 0;   max = 10;}
    if ((!scopesettings.long_mode) &&(scopesettings.waveviewmode)) {min = 11;  max = ((sizeof(time_div_texts) / sizeof(int8 *)) - 1); }
    if(!scopesettings.waveviewmode) {min = 0;  max = ((sizeof(time_div_texts) / sizeof(int8 *)) - 1); }
      
    //Check if touch on the left of the center line
    //if(previousxtouch < 358)
    if(previousxtouch < 358)
    {   
      if((previousytouch > 100)&&(previousytouch < 410))
      {
        //Short time base
        //Check if not already on the highest setting (200mS/div)
        //Long time base
        //Check if not already on the highest setting (50s/div)
        if(scopesettings.timeperdiv > min)
        {
          //Go up in time by taking one of the setting
          scopesettings.timeperdiv--;
        }
        scope_set_timebase();
      }    
      else if((previousytouch < 100) && !scopesettings.tapvdiv_off)     //v1.00y6: switchable
      { 
        //Only if channel is enabled
        if(scopesettings.channel1.enable)
        {
          //Check if setting not already on max
          if(scopesettings.channel1.displayvoltperdiv < 6)
          {
              //Step up to the next setting. (Lowering the setting)
              scopesettings.channel1.displayvoltperdiv++;

              //Show the change on the screen
              scope_channel_settings(&scopesettings.channel1, 0);

              //Only update the FPGA in run mode
              //For waveform view mode the stop state is forced and can't be changed
              if(scopesettings.runstate) match_volt_per_div_settings(&scopesettings.channel1);
              //v1.01i1: Keep trigger level in volts
              scope_trigger_keep_volts(&scopesettings.channel1, scopesettings.channel1.displayvoltperdiv -1);
          }
        }
      }    
      else if((previousytouch > 410) && !scopesettings.tapvdiv_off)     //v1.00y6: switchable
      {
        //Only if channel is enabled
        if(scopesettings.channel1.enable)
        {
          //Check if setting not already on min
          if(scopesettings.channel1.displayvoltperdiv > 0)
          {
            //Step down to the next setting. (Increasing the setting)
            scopesettings.channel1.displayvoltperdiv--;

            //Show the change on the screen
            scope_channel_settings(&scopesettings.channel1, 0);

            //Only update the FPGA in run mode
            //For waveform view mode the stop state is forced and can't be changed
            if(scopesettings.runstate) match_volt_per_div_settings(&scopesettings.channel1);
            //v1.01i1: Keep trigger level in volts
            scope_trigger_keep_volts(&scopesettings.channel1, scopesettings.channel1.displayvoltperdiv +1);
          }
        }
      }

    }
  //****************************************************************************
    //Check if touch on the right of the center line
    else if(previousxtouch > 362)
    { 
      if((previousytouch > 100)&&(previousytouch < 410))
      { //Long time base
        //Check if not already on the lowest setting (100ms/div)
        //Short time base
        //Check if not already on the lowest setting (5nS/div)
        if(scopesettings.timeperdiv < max)
        {
          //Go down in time by adding one to the setting
          scopesettings.timeperdiv++;
        }    
        scope_set_timebase();
      }    
      else if((previousytouch < 100) && !scopesettings.tapvdiv_off)     //v1.00y6: switchable
      { 
        //Only if channel is enabled
        if(scopesettings.channel2.enable)
        {
          //Check if setting not already on max
          if(scopesettings.channel2.displayvoltperdiv < 6)
          {
            //Step up to the next setting. (Lowering the setting)
            scopesettings.channel2.displayvoltperdiv++;

            //Show the change on the screen
            scope_channel_settings(&scopesettings.channel2, 0);

            //Only update the FPGA in run mode
            //For waveform view mode the stop state is forced and can't be changed
            if(scopesettings.runstate) match_volt_per_div_settings(&scopesettings.channel2);
            //v1.01i1: Keep trigger level in volts
            scope_trigger_keep_volts(&scopesettings.channel2, scopesettings.channel2.displayvoltperdiv -1);
          }
        }
      }
      else if((previousytouch > 410) && !scopesettings.tapvdiv_off)     //v1.00y6: switchable
      {
        //Only if channel is enabled
        if(scopesettings.channel2.enable)
        {
          //Check if setting not already on min
          if(scopesettings.channel2.displayvoltperdiv > 0)
          {
            //Step down to the next setting. (Increasing the setting)
            scopesettings.channel2.displayvoltperdiv--;

            //Show the change on the screen
            scope_channel_settings(&scopesettings.channel2, 0);

            //Only update the FPGA in run mode
            //For waveform view mode the stop state is forced and can't be changed
            if(scopesettings.runstate) match_volt_per_div_settings(&scopesettings.channel2);
            //v1.01i1: Keep trigger level in volts
            scope_trigger_keep_volts(&scopesettings.channel2, scopesettings.channel2.displayvoltperdiv +1);
          }
        }
      }
    }
    
  }
  
}
    
//----------------------------------------------------------------------------------------------------------------------------------
  
  void scope_set_timebase(void)
  {
     //Scope mode, long base skip 20 & 50ms/div
    if(!scopesettings.waveviewmode) 
    {   
        if(scopesettings.timeperdiv == 9)  {scopesettings.timeperdiv = 11;scopesettings.long_mode = 0;}      //9 11
        if(scopesettings.timeperdiv == 10) {scopesettings.timeperdiv = 8;scopesettings.long_mode = 1;}       //10 8
    } 

    //v1.00v5: the spectrum and the frequency response views have no roll mode, they stop at the longest short time base
    if((spectrum_is_active() || bode_is_active()) && (scopesettings.timeperdiv < 11))
      scopesettings.timeperdiv = 11;
 
    //Long time base
    if (scopesettings.timeperdiv < 11)  //9
    {   scopesettings.long_mode = 1;
        //Send the time base command for the long time base
        fpga_set_long_timebase(scopesettings.timeperdiv);
    }else 
    {   //Short time base
        scopesettings.long_mode = 0;
        scopesettings.display_data_done = 1;
        //Send the time base command for the sort time base
        fpga_set_time_base(scopesettings.timeperdiv);
    }

    //For time per div set with tapping on the screen the direct relation between the time per div and the sample rate is set
    //but only when the scope is running and set short time base. Otherwise the sample rate of the acquired buffer still is valid.
    //if((scopesettings.runstate))    //ked bezi urob
    //if((scopesettings.runstate)||(scopesettings.triggermode == 1))//ok //ked bezi urob
    //if(scopesettings.runstate)   
    //ak niesme v view mode tak urob
    //if(!scopesettings.waveviewmode) 
    if(((previousytouch < 240)&&(!scopesettings.waveviewmode)&&(scopesettings.triggermode == 1))||(scopesettings.long_mode)||(scopesettings.runstate))  //switch all sample and time per div
    {
        
        //Set the sample rate that belongs to the selected time per div setting
         
        //if (scopesettings.samplecount == 15000)scopesettings.samplerate = time_per_div_sample_rate_15k[scopesettings.timeperdiv];  
          //else scopesettings.samplerate = time_per_div_sample_rate[scopesettings.timeperdiv]; 
  
        scopesettings.samplerate = time_per_div_sample_rate[scopesettings.timeperdiv]; 
        
        //Set the new setting in the FPGA
        fpga_set_sample_rate(scopesettings.samplerate);
    
        if((scopesettings.triggermode == 1)) //if single mode
        {   //one shot 
            scopesettings.runstate=1; 
            //Display the changed state
            scope_run_stop_text();
        }
      //nebezi nemaz obrazovku
      //if(scopesettings.runstate) //ok
    //if((scopesettings.triggermode != 1)||(scopesettings.long_mode)) scope_preset_values(); 
        scope_preset_values(); 
    }
    

    
    //if((scopesettings.triggermode == 1)) 
        //scope_display_trace_data();
    
    //Update the current position Update screen triger position 
  //scopesettings.triggerhorizontalposition = fpgasettings.settriggerpoint;
    
    // Po zmene zoomu hneď skorigujeme polohu, aby signál neodletel preč
    //if(!scopesettings.waveviewmode) check_trigger_visual_limits(); 
    check_trigger_visual_limits(); 
  
    //Show he new setting on the display
    scope_acqusition_settings(0);
    
    //Update screen triger position  
    //move_trigger_point_position();
}
//----------------------------------------------------------------------------------------------------------------------------------
 
  void scope_preset_values(void)
{
    //v1.00z0: the logger roll of the port draws its record itself (RUN: a new record, STOP: the record again)
    if(scope_roll_live())
    {
      scope_roll_preset();
      return;
    }

    //Use a separate buffer to clear the screen
    display_set_screen_buffer(displaybuffertmp);
  
    //Clear the trace portion of the screen
    display_set_fg_color(BLACK_COLOR);
    display_fill_rect(0, 48, 730, 432); //display_fill_rect(2, 48, 728, 432);
    
  if(scopesettings.long_mode) //if set long time base, no drawn.
  {
      
    scopesettings.xpos = 4;
    scopesettings.lastx = 3;
    scopesettings.count = 0;
    
    //scopesettings.lastx=726;
    
    memset(channel1tracebuffer, 128, sizeof(channel1tracebuffer));
    memset(channel2tracebuffer, 128, sizeof(channel2tracebuffer));
    
    
    //Auto mode - set flag, signal is triggered=1 
    if(scopesettings.triggermode) triggerlong = 0; else triggerlong = 1;
    
    //y position for the channel 1 trace center pointer.
    scopesettings.channel1.sample1 = 442 - scopesettings.channel1.traceposition;//441
    //y position for the channel 2 trace center pointer.
    scopesettings.channel2.sample1 = 442 - scopesettings.channel2.traceposition;//441  
    
  } 
  else //if((scopesettings.runstate))//1-run
  {
    if((scopesettings.runstate)||(!scopesettings.waveviewmode) )//ok 1-run  1 - wavwe mode opravit?
    { 
        memset(channel1tracebuffer, 128, sizeof(channel1tracebuffer));
        memset(channel2tracebuffer, 128, sizeof(channel2tracebuffer));
    }
    
  scope_display_trace_data();
  }

    //v1.00t4: the spectrum analyser and the frequency response views draw their own screen (scope_display_trace_data
    //above); the scope grid, cursors and pointers drawn over it flickered through when the time base changed
    if((spectrum_is_active() || bode_is_active()) && !scopesettings.waveviewmode)
      return;
    
    //Check if not in waveform view mode (Scope mode) with grid disabled
    if((!scopesettings.waveviewmode) || (scopesettings.gridenable))
    {
        //Draw the grid lines and dots based on the grid brightness setting
        scope_draw_grid();
    }
    
    //Draw the cursors with their measurement displays
    scope_draw_time_cursors();
    scope_draw_volt_cursors();
    scope_display_cursor_measurements();
    
    //Draw the signal center, trigger level and trigger position pointers
    scope_draw_pointers();
     
    //Copy it to the actual screen buffer
    display_set_source_buffer(displaybuffertmp);//1
    display_set_screen_buffer((uint16 *)maindisplaybuffer);
    display_copy_rect_to_screen(0, 48, 730, 432);  //44 728 434  
}
  
//----------------------------------------------------------------------------------------------------------------------------------
 
  void scope_clear_wavescreen(void)
{
  //Flag READY to start convert
  scopesettings.display_data_done = 1;
  scopesettings.conversion_done = 0;
  
    //if((scopesettings.runstate)||(!scopesettings.waveviewmode) )//ok 1-run  1 - wavwe mode opravit?
    //{ 
        memset(channel1tracebuffer, 128, sizeof(channel1tracebuffer));
        memset(channel2tracebuffer, 128, sizeof(channel2tracebuffer));
    //}
    
  //scope_display_trace_data();
        
      //Check if channel1 is enabled
  //if(scopesettings.channel1.enable) scope_display_channel_linear_trace_old(&scopesettings.channel1);
      //Check if channel1 is enabled
  //if(scopesettings.channel2.enable) scope_display_channel_linear_trace_old(&scopesettings.channel2);
  
    /*
  //Check if not in waveform view mode (Scope mode) with grid disabled
  if((!scopesettings.waveviewmode) || (scopesettings.gridenable))
  {
    //Draw the grid lines and dots based on the grid brightness setting
    scope_draw_grid();
  }
    
  //Draw the cursors with their measurement displays
  scope_draw_time_cursors();
  scope_draw_volt_cursors();
  scope_display_cursor_measurements();
    
  //Draw the signal center, trigger level and trigger position pointers
  scope_draw_pointers();
*/
}
  
//----------------------------------------------------------------------------------------------------------------------------------

void scope_draw_pointers(void)
{
  int32 position;

  //Draw channel 1 pointer when it is enabled
  if(scopesettings.channel1.enable)
  {
    //Set the colors for drawing
    display_set_fg_color(CHANNEL1_COLOR);
    display_set_bg_color(BLACK_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Check if in normal or x-y display mode
    if(scopesettings.xymodedisplay == 0)
    {
      //y position for the channel 1 trace center pointer.
      position = 442 - scopesettings.channel1.traceposition;//441

      //Limit on the top of the displayable region
      if(position < 49)//44
      {
        position = 49;
      }
      //Limit on the bottom of the displayable region
      else if(position > 442)//441
      {
        position = 442;
      }

      //Draw the pointer
      display_left_pointer(2, position, '1');

      //v1.01f2: the DC offset beside the pointer for 1.5 s after a change
      scope_draw_offset_text(&scopesettings.channel1, 0, position);
    }
    else
    {
      //y position for the channel 1 trace center pointer.
      position = 157 + scopesettings.channel1.traceposition;

      //Limit on the left of the active range
      if(position < 166)
      {
        position = 166;
      }
      //Limit on the right of the active range
      else if(position > 548)
      {
        position = 548;
      }

      //Draw the pointer
      display_top_pointer(position, 47, '1');
    }
  }

  //Draw channel 2 pointer when it is enabled
  if(scopesettings.channel2.enable)
  {
    //y position for the channel 2 trace center pointer
    position = 442 - scopesettings.channel2.traceposition;//441

    //Limit on the top of the displayable region
    if(position < 49)//44
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //Set the colors for drawing
    display_set_fg_color(CHANNEL2_COLOR);
    display_set_bg_color(BLACK_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Draw the pointer
    display_left_pointer(2, position, '2');

    //v1.01f2: the DC offset beside the pointer for 1.5 s after a change
    if(scopesettings.xymodedisplay == 0)
      scope_draw_offset_text(&scopesettings.channel2, 1, position);
  }
  //----------------------------------------------------------------
  
  //Draw ref1 pointer when it is enabled
  if(scopesettings.ref1)
  {
    //y position for the ref 1 trace center pointer
    position = 442 - scopesettings.ch_ref1.traceposition;//441

    //Limit on the top of the displayable region
    if(position < 49)//44
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //Set the colors for drawing
    display_set_fg_color(scopesettings.ch_ref1.color);
    display_set_bg_color(WHITE_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Draw the pointer
    display_left_REF_pointer(2, position, '1');
    scope_ref_screen_name(1, position);     //v1.01i1: the name of the REF file
  }
  
  //Draw ref2 pointer when it is enabled
  if(scopesettings.ref2)
  {
    //y position for the ref 2 trace center pointer
    position = 442 - scopesettings.ch_ref2.traceposition;//441

    //Limit on the top of the displayable region
    if(position < 49)//44
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //Set the colors for drawing
    display_set_fg_color(scopesettings.ch_ref2.color);
    display_set_bg_color(WHITE_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Draw the pointer
    display_left_REF_pointer(2, position, '2');
    scope_ref_screen_name(2, position);     //v1.01i1: the name of the REF file
  }
  
  //Draw ref3 pointer when it is enabled
  if(scopesettings.ref3)
  {
    //y position for the ref 3 trace center pointer
    position = 442 - scopesettings.ch_ref3.traceposition;//441

    //Limit on the top of the displayable region
    if(position < 49)//44
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //Set the colors for drawing
    display_set_fg_color(scopesettings.ch_ref3.color);
    display_set_bg_color(WHITE_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Draw the pointer
    display_left_REF_pointer(2, position, '3');
    scope_ref_screen_name(3, position);     //v1.01i1: the name of the REF file
  }
  
  //Draw ref4 pointer when it is enabled
  if(scopesettings.ref4)
  {
    //y position for the ref 4 trace center pointer
    position = 442 - scopesettings.ch_ref4.traceposition;//441

    //Limit on the top of the displayable region
    if(position < 49)//44
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //Set the colors for drawing
    display_set_fg_color(scopesettings.ch_ref4.color);
    display_set_bg_color(WHITE_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Draw the pointer
    display_left_REF_pointer(2, position, '4');
    scope_ref_screen_name(4, position);     //v1.01i1: the name of the REF file
  }
  
  //Draw ref5 pointer when it is enabled
  if(scopesettings.ref5)
  {
    //y position for the ref 1 trace center pointer
    position = 442 - scopesettings.ch_ref5.traceposition;//441

    //Limit on the top of the displayable region
    if(position < 49)//44
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //Set the colors for drawing
    display_set_fg_color(scopesettings.ch_ref5.color);
    display_set_bg_color(WHITE_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Draw the pointer
    display_left_REF_pointer(2, position, '5');
    scope_ref_screen_name(5, position);     //v1.01i1: the name of the REF file
  }
  
  //Draw ref6 pointer when it is enabled
  if(scopesettings.ref6)
  {
    //y position for the ref 2 trace center pointer
    position = 442 - scopesettings.ch_ref6.traceposition;//441

    //Limit on the top of the displayable region
    if(position < 49)//44
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //Set the colors for drawing
    display_set_fg_color(scopesettings.ch_ref6.color);
    display_set_bg_color(WHITE_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Draw the pointer
    display_left_REF_pointer(2, position, '6');
    scope_ref_screen_name(6, position);     //v1.01i1: the name of the REF file
  }
  
  //Draw ref7 pointer when it is enabled
  if(scopesettings.ref7)
  {
    //y position for the ref 3 trace center pointer
    position = 442 - scopesettings.ch_ref7.traceposition;//441

    //Limit on the top of the displayable region
    if(position < 49)//44
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //Set the colors for drawing
    display_set_fg_color(scopesettings.ch_ref7.color);
    display_set_bg_color(WHITE_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Draw the pointer
    display_left_REF_pointer(2, position, '7');
    scope_ref_screen_name(7, position);     //v1.01i1: the name of the REF file
  }
  
  //Draw ref8 pointer when it is enabled
  if(scopesettings.ref8)
  {
    //y position for the ref 4 trace center pointer
    position = 442 - scopesettings.ch_ref8.traceposition;//441

    //Limit on the top of the displayable region
    if(position < 49)//44
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //Set the colors for drawing
    display_set_fg_color(scopesettings.ch_ref8.color);
    display_set_bg_color(WHITE_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_0);

    //Draw the pointer
    display_left_REF_pointer(2, position, '8');
    scope_ref_screen_name(8, position);     //v1.01i1: the name of the REF file
  }
  
  //----------------------------------------------------------------

  //Need to think about trigger position in 200mS - 20mS/div settings. Not sure if they work or need to be done in software
  //The original scope does not show them for 50mS and 20mS/div

  //Draw trigger position and level pointer when in normal display mode & sortmode or (long mode with single & normal trigger)
  if((scopesettings.xymodedisplay == 0)&&((!scopesettings.long_mode)||(scopesettings.triggermode)))
  {
    //Set the colors for drawing
    if(disp_have_trigger == 1) display_set_fg_color(TRIGGER_COLOR); 
    else display_set_fg_color(RED_COLOR);
    display_set_bg_color(BLACK_COLOR);

    //Select the font for this pointer id
    display_set_font(&font_3); 
    
    //v1.00z1: no trigger position pointer in the logger roll (the newest column is always at the right edge)
    if(!scope_roll_ui())
    {
    //x position for the trigger position pointer
    position = scopesettings.triggerhorizontalposition;

    //v1.01h9: the tip of the pointer (column 7 of top_pointer_icon) on the trigger crossing of the trace; it was drawn
    //from triggerhorizontalposition, 4 px (normal record) or 7 px (record shorter than the screen) right of it
    if(disp_trigger_x >= 0)
    {
      if(disp_trigger_x < 3)
        position = -1;
      else if(disp_trigger_x > 727)
        position = 714;
      else
      {
        position = disp_trigger_x - 7;

        if(position < 3)
          position = 3;
        else if(position > 713)
          position = 713;
      }
    }

    //Limit on the left of the displayable region
    if(position < 3)//3
    { //Out of limit on the left of the displayable region
      display_right_pointer(3, 48, 'H');//45
    }
    //Limit on the right of the displayable region
    else if(position > 713)
    {//Out of limit on the right of the displayable region
      display_left_pointer(706, 48, 'H');//45
    }
    else 
    //Draw the pointer
    display_top_pointer(position, 48, 'H');//47 45
    }
    
    //-----------------------------------------------------
    //y position for the trigger level pointer
#if 0     //v1.01f0: the set position
    position = 442 - scopesettings.triggerverticalposition;//441
#endif
    //v1.01f0: where the trace draws the level the FPGA really gets (moves in ADC code steps)
    position = 442 - scope_trigger_marker_position();

    //Limit on the top of the displayable region
    if(position < 49)
    {
      position = 49;
    }
    //Limit on the bottom of the displayable region
    else if(position > 442)//441
    {
      position = 442;
    }

    //v1.00z8: the EXT trigger of 0x2050 / 0x3050 has a fixed logic level: an orange "E" pointer in the middle of the
    //grid that can not be moved, filled when the pin is high, an outline when it is low (0x28 bit 0)
    if(scope_ext_trigger_active())
    {
      scope_draw_ext_pointer();
      return;
    }

    //Need to reset the fore ground color
    //Select the channel based on the current trigger color
    if(scopesettings.triggerchannel == 0) display_set_fg_color(CHANNEL1_COLOR);
            else display_set_fg_color(CHANNEL2_COLOR);   
    

    //Draw the pointer
    //display_right_pointer(707, position, 'T');
    //v1.01a1: the T one row higher, centred in the pointer as the E of the EXT pointer (glyph rows 3 .. 12 of 14)
    //v1.01i1: while the level moves (and 1.5 s after, as the text) a dashed line in the channel colour across the
    //grid on the level the FPGA gets: the pointer tip (row 6) is where the trace draws that level (448 - height)
    if(scope_trigger_line_active())
    {
      int32 ly = 448 - scope_trigger_marker_position();

#if 0 //v1.01i4: the line ends 8 px before the level text (a '-' sign merged with it)
      if((ly >= 49) && (ly <= 447))
        display_draw_horz_dashes(ly, 6, 725, 3, 3);
#endif
      //The text (x 640, drawn while the line is shown) crosses the line row: the line stops at 632
      if((ly >= 49) && (ly <= 447))
        display_draw_horz_dashes(ly, 6, 631, 3, 3);
    }

    display_right_pointer(707, position, ' ');
    display_set_fg_color(BLACK_COLOR);
    display_character(707 + 9, position - 1, 'T');

    //v1.00z8: the trigger level as a voltage left of the pointer while it moves and 1.5 s after
    scope_draw_trigger_level_text(position);
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00z8: EXT trigger pointer and the trigger level text

uint32 trig_text_until = 0;     //timer0 ticks (ms) until the trigger level text is shown
uint8  trig_text_shown = 0;     //the text is on the screen (scope_trigger_text_tick removes it)
uint8  trig_line_hidden = 0;    //v1.01k0: set by touch_handler while a trace is dragged (up / down or left / right)

//v1.01i1: the trigger level line is shown with the level text (moving, a tap on the T pointer, 50 %, V/div with
//Keep trigger level in volts): channel triggers only
uint32 scope_trigger_line_active(void)
{
  //v1.01k0: no line while a trace is dragged with the finger
  if(trig_line_hidden)
    return(0);

  return(trig_text_until && ((int32)(timer0_get_ticks() - trig_text_until) < 0) && (scopesettings.triggerchannel < 2));
}

uint32 scope_ext_trigger_active(void)
{
  return(FPGA_IS_153F_PORT() && (scopesettings.triggerchannel == 2));
}

//v1.00z9: a pixel of right_pointer_icon (21 x 14, 3 bytes per row); outside the bitmap: 0
static uint32 ext_ptr_bit(int32 r, int32 c)
{
  if((r < 0) || (r > 13) || (c < 0) || (c > 20))
    return(0);

  return((right_pointer_icon[(r * 3) + (c >> 3)] >> (7 - (c & 7))) & 1);
}

void scope_draw_ext_pointer(void)
{
  int32 x = 707, y = 241;
  uint32 high = 1;

  //The pin state (not in the viewer: no FPGA there)
  if(!scopesettings.waveviewmode)
  {
    fpga_write_cmd(0x28);
    high = fpga_read_byte() & 0x01;
  }

  display_set_fg_color(ORANGE_COLOR);
  display_set_bg_color(BLACK_COLOR);
  display_set_font(&font_3);

  //v1.00z9: the outline from the pointer bitmap itself (the drawn lines of z8 were not symmetric) and the E one row
  //higher, centred in the 14 rows (the glyph has rows 3 .. 12)
#if 0
  if(high)
  {
    display_right_pointer(x, y, 'E');
    return;
  }

  //Low: the outline of the pointer shape (right_pointer_icon: tip at the left, body x + 6 .. x + 20, 14 rows)
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(x, y, 21, 14);
  display_set_fg_color(ORANGE_COLOR);
  display_draw_line(x + 6,  y,      x + 20, y);
  display_draw_line(x + 20, y,      x + 20, y + 13);
  display_draw_line(x + 6,  y + 13, x + 20, y + 13);
  display_draw_line(x + 6,  y,      x,      y + 6);
  display_draw_line(x,      y + 7,  x + 6,  y + 13);
  display_draw_line(x,      y + 6,  x,      y + 7);
  display_character(x + 9, y, 'E');
#endif
  {
    int32 r, c;

    display_set_fg_color(BLACK_COLOR);
    display_fill_rect(x, y, 21, 14);
    display_set_fg_color(ORANGE_COLOR);

    for(r = 0; r < 14; r++)
    {
      for(c = 0; c < 21; c++)
      {
        if(!ext_ptr_bit(r, c))
          continue;

        //Filled (high): every pixel; outline (low): a pixel with an empty neighbour or on the bitmap edge
        if(high || !ext_ptr_bit(r - 1, c) || !ext_ptr_bit(r + 1, c) || !ext_ptr_bit(r, c - 1) || !ext_ptr_bit(r, c + 1))
          display_draw_pixel(x + c, y + r);
      }
    }

    //The E: black in the filled pointer, orange in the outline
    display_set_fg_color(high ? BLACK_COLOR : ORANGE_COLOR);
    display_character(x + 9, y - 1, 'E');
  }
}

//The trigger level relative to the trigger channel's zero (same conversion as the volt cursors)
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01f2: manual DC offset (Offset + / - on the V/div buttons of a channel) and the DC offset kept during AC coupling

static uint32 ofs_text_until[2] = { 0, 0 };     //timer0 ticks until the offset text of the channel is shown

//The microvolts at the input (probe 1x) of one 1/16 code of the channel (Q8, i.e. x 256)
#if 0 //v1.01f3: also used by the diagnostics (DC offset tab), the calculation unchanged
static int64 scope_uv16_q8(PCHANNELSETTINGS s)
#endif
int64 scope_uv16_q8(PCHANNELSETTINGS s)
{
  const VOLTCALCDATA *v = &volt_calc_data[1][(s->displayvoltperdiv < 7) ? s->displayvoltperdiv : 6];
  int64 q = (int64)s->input_calibration[s->samplevoltperdiv] * v->mul_factor * 10;     //uV per code x 2^21

  if(s->displayvoltperdiv != s->samplevoltperdiv)
    q = (q * vertical_scaling_factors[s->displayvoltperdiv][s->samplevoltperdiv]) / 10000;

  return(q >> 17);     //uV per 1/16 code x 2^8
}

//The DC offset as the voltage of the zero line above the middle of the ADC range, in the units of scope_print_value
//(volt_calc_data of the channel, incl. the probe): + when the offset has moved the trace up
static int32 scope_offset_value(PCHANNELSETTINGS s)
{
  PVOLTCALCDATA vcd = (PVOLTCALCDATA)&volt_calc_data[s->magnification][s->displayvoltperdiv];
  int64 px16 = ((int64)(-channel_dc_shift16(s)) * s->input_calibration[s->samplevoltperdiv]) >> VOLTAGE_SHIFTER;

  if(s->displayvoltperdiv != s->samplevoltperdiv)
    px16 = (px16 * vertical_scaling_factors[s->displayvoltperdiv][s->samplevoltperdiv]) / 10000;

  return((int32)((px16 * vcd->mul_factor) >> 4));
}

//The offset text beside the channel pointer for 1.5 s
void scope_offset_text_show(uint32 ch)
{
  ofs_text_until[ch & 1] = timer0_get_ticks() + 1500;

  if(!ofs_text_until[ch & 1])
    ofs_text_until[ch & 1] = 1;
}

void scope_draw_offset_text(PCHANNELSETTINGS s, uint32 ch, int32 ypos)
{
  PVOLTCALCDATA vcd;
  char text[24];

  ch &= 1;

  if(!ofs_text_until[ch])
    return;

  if((int32)(timer0_get_ticks() - ofs_text_until[ch]) >= 0)
  {
    ofs_text_until[ch] = 0;
    return;
  }

  vcd = (PVOLTCALCDATA)&volt_calc_data[s->magnification][s->displayvoltperdiv];
  scope_print_value(text, scope_offset_value(s), vcd->volt_scale, "Ofs ", s->V_A ? "A" : "V");

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(24, ypos, 96, 14);
  display_set_fg_color(s->color);
  display_set_font(&font_0);
  display_text(26, ypos, text);
}

//One step of the manual DC offset: dir +1 moves the trace (and its zero line) up by one ADC code, -1 down. The offset
//PWM moves the ADC range by the same codes and the trace position by the same pixels the other way, so the middle of
//the ADC range stays on its screen height: the signal moves with the trace and does not leave the ADC range because of
//the step. 0 when a limit stops it (ADC range +-127 codes, DC_OFFSET_MAX, PWM 0..65535, trace position 0..399).
uint32 scope_channel_offset_step(PCHANNELSETTINGS s, int32 dir)
{
  int32 d_old = s->dcoffset, d_new = d_old, codes, px_old, px_new, tp, pwm;

  codes  = (channel_dc_shift16(s) + 8) >> 4;
  px_old = channel_dc_shift_px(s);

  //The next code that gives another offset PWM (with a coarse step two codes can round to the same PWM)
  while(d_new == d_old)
  {
    codes -= dir;

    if((codes > 127) || (codes < -127))
      return(0);

    d_new = channel_dc_offset_for_codes(s, codes);

    if((d_new == d_old) && ((d_new >= DC_OFFSET_MAX) || (d_new <= -DC_OFFSET_MAX)))
      return(0);
  }

  pwm = (int32)s->dc_calibration_offset[s->samplevoltperdiv] + d_new;

  if((pwm < 0) || (pwm > 65535))
    return(0);

  s->dcoffset = (int16)d_new;
  px_new = channel_dc_shift_px(s);

  tp = (int32)s->traceposition + px_old - px_new;

  if((tp < 0) || (tp > 399))
  {
    s->dcoffset = (int16)d_old;
    return(0);
  }

  s->traceposition = (uint16)tp;

  fpga_set_channel_offset(s);

  return(1);
}

//Still touched after ms milliseconds (0 as soon as the touch is released)
static uint32 scope_offset_still_held(uint32 ms)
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

//The Offset + (minus 0) / Offset - (minus 1) button of a channel: one code at once, held again after 400 ms, then every
//80 ms, after 20 repeats 5 codes a step. DC coupling only (the offset is 0 in AC).
void scope_channel_offset_buttons(PCHANNELSETTINGS s, uint32 minus)
{
  uint32 ch = (s == &scopesettings.channel2) ? 1 : 0, rep = 0;
  int32  step;

  scope_channel_sensitivity_control(s, minus ? 1 : 0, 1);

  if(s->enable && !s->coupling)
  {
    while(1)
    {
      step = (rep >= 20) ? 5 : 1;

      while(step--)
        if(!scope_channel_offset_step(s, minus ? -1 : 1))
          break;

      scope_offset_text_show(ch);

      //The zero line and the text at once; the trace follows with the next record
      scope_display_trace_data();

      if(!scope_offset_still_held(rep ? 80 : 400))
        break;

      rep++;
    }
  }

  tp_i2c_wait_for_touch_release();

  scope_channel_sensitivity_control(s, minus ? 1 : 0, 0);
}

//AC coupling: the DC offset of the channel kept as mV at the input (probe 1x), so on DC it is the same voltage also
//after a change of the volts per division
void scope_dc_offset_keep(PCHANNELSETTINGS s)
{
  uint32 ch = (s == &scopesettings.channel2) ? 1 : 0;
#if 0     //v1.01h9: with the invert sign, an invert change in AC turned the offset round
  int64  uv = ((int64)channel_dc_shift16(s) * scope_uv16_q8(s)) >> 8;
#endif
  int64  uv = ((int64)channel_dc_shift16_hw(s) * scope_uv16_q8(s)) >> 8;     //v1.01h9: hardware sense
  int64  mv = (uv >= 0) ? ((uv + 500) / 1000) : ((uv - 500) / 1000);

  if(mv > 32767)  mv = 32767;
  if(mv < -32767) mv = -32767;

  scope_dc_saved_mv[ch] = (int16)mv;
  scope_dc_saved_ok[ch] = 1;
}

//DC coupling again: the kept DC offset for the current range (limited to +-127 codes); the trace position stays
void scope_dc_offset_restore(PCHANNELSETTINGS s)
{
  uint32 ch = (s == &scopesettings.channel2) ? 1 : 0;
  int64  q8 = scope_uv16_q8(s), c16;
  int32  codes;

  if(!scope_dc_saved_ok[ch] || (q8 <= 0))
    return;

  c16   = (((int64)scope_dc_saved_mv[ch] * 1000) << 8) / q8;
  codes = (int32)((c16 >= 0) ? ((c16 + 8) / 16) : ((c16 - 8) / 16));

  if(codes > 127)  codes = 127;
  if(codes < -127) codes = -127;

  //v1.01h9: the kept value is in the hardware sense, channel_dc_offset_for_codes takes the invert sense
  if(s->invert)
    codes = -codes;

  s->dcoffset = (int16)channel_dc_offset_for_codes(s, codes);
}

//v1.01f0: the height of the trigger level above the channel's zero line (traceposition) in 1/16 pixel: the display
//code of the level (fpga_trigger_level_code) with input_calibration, the volt/div scaling and the DC offset shift as
//the trace uses them
int32 scope_trigger_level_px16(PCHANNELSETTINGS s)
{
  //v1.01i1: the calculation for any position in scope_trigger_level_px16_at
  return(scope_trigger_level_px16_at(s, scopesettings.triggerverticalposition));
}

int32 scope_trigger_level_px16_at(PCHANNELSETTINGS s, int32 position)
{
  int32 level = fpga_trigger_level_code(s, position);
  int32 px16  = (int32)((((int64)(level - 128) << 4) * s->input_calibration[s->samplevoltperdiv]) >> VOLTAGE_SHIFTER);

  if(s->displayvoltperdiv != s->samplevoltperdiv)
    px16 = (px16 * vertical_scaling_factors[s->displayvoltperdiv][s->samplevoltperdiv]) / 10000;

  return(px16 + (channel_dc_shift_px(s) << 4));
}

//v1.01f0: the screen position of the trigger level marker: where the trace draws a sample of the level the FPGA gets
//(the display code nearest to the set position), so the trace touches the marker exactly when it reaches the trigger
//level and the marker moves in ADC code steps (about 3.6 pixels on 50 mV/div). The set position
//(scopesettings.triggerverticalposition) keeps its one pixel steps. EXT: the set position.
int32 scope_trigger_marker_position(void)
{
  PCHANNELSETTINGS s;

  if(scopesettings.triggerchannel > 1)
    return(scopesettings.triggerverticalposition);

  s = (scopesettings.triggerchannel == 1) ? &scopesettings.channel2 : &scopesettings.channel1;

  return(fpga_trigger_code_to_position(s, fpga_trigger_level_code(s, scopesettings.triggerverticalposition)));
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01i1: Settings > Measure > Trigger "Keep trigger level in volts (V/div)": after a V/div change of the trigger channel
//the level is set to the same voltage. The voltage is the one of the level text: px16 x mul_factor (the volt_scale of a
//magnification row is the same for all V/div). The target is kept while the level is not moved otherwise, so going
//back to the first range gives exactly the first position (no rounding steps add up). A level outside the move range
//is set on its edge and the text is red.

static int64  trig_keep_target  = 0;     //px16 x mul_factor of the wanted level
static uint8  trig_keep_valid   = 0;
static uint8  trig_keep_ch      = 0;
static uint8  trig_keep_mag     = 0;
static uint16 trig_keep_pos     = 0;     //the position set for the target
static uint16 trig_keep_trace   = 0;     //the trace position and DC offset it belongs to
static int16  trig_keep_dc      = 0;
uint8         trig_keep_clipped = 0;     //the target is outside the range: the text red

static int64 trig_keep_value(PCHANNELSETTINGS s, int32 position)
{
  return((int64)scope_trigger_level_px16_at(s, position) * volt_calc_data[s->magnification][s->displayvoltperdiv].mul_factor);
}

//Called after the displayvoltperdiv of s changed from oldvdiv (and the FPGA got the new range when running)
void scope_trigger_keep_volts(PCHANNELSETTINGS s, uint32 oldvdiv)
{
  uint32 ch = (s == &scopesettings.channel2) ? 1 : 0;
  uint8  nd, ns;
  int64  target, v, e, beste;
  int32  pos, best, p0, mul;

  //Not in the viewer of a saved file (its level is not moved there)
  if(!trig_keep_volts || scopesettings.waveviewmode || (scopesettings.triggerchannel != ch) || (oldvdiv == s->displayvoltperdiv) || (oldvdiv > 6) ||
     ((scopesettings.long_mode) && (!scopesettings.triggermode)))
    return;

  //The target: kept when nothing else moved the level, else the voltage on the old range
  if(trig_keep_valid && (trig_keep_ch == ch) && (trig_keep_mag == s->magnification) &&
     (trig_keep_pos == scopesettings.triggerverticalposition) && (trig_keep_trace == s->traceposition) &&
     (trig_keep_dc == s->dcoffset))
  {
    target = trig_keep_target;
  }
  else
  {
    nd = s->displayvoltperdiv;
    ns = s->samplevoltperdiv;

    //The old range as it was set (running: sampled on it too)
    s->displayvoltperdiv = (uint8)oldvdiv;

    if(scopesettings.runstate)
      s->samplevoltperdiv = (uint8)oldvdiv;

    target = trig_keep_value(s, scopesettings.triggerverticalposition);

    s->displayvoltperdiv = nd;
    s->samplevoltperdiv  = ns;
  }

  //First estimate from the scale only, then the nearest real level around it
  mul = volt_calc_data[s->magnification][s->displayvoltperdiv].mul_factor;

  if(mul <= 0)
    return;

  p0 = (int32)s->traceposition + channel_dc_shift_px(s) + (int32)((target / mul) / 16);

  best  = p0;
  beste = -1;

  for(pos = p0 - 16; pos <= p0 + 16; pos++)
  {
    v = trig_keep_value(s, pos);
    e = v - target;

    if(e < 0)
      e = -e;

    if((beste < 0) || (e < beste))
    {
      beste = e;
      best  = pos;
    }
  }

  //The move range of the level (change_trigger_level_offset)
  trig_keep_clipped = 0;

  if(best < 6)
  {
    best = 6;
    trig_keep_clipped = 1;
  }
  else if(best > 396)
  {
    best = 396;
    trig_keep_clipped = 1;
  }

  scopesettings.triggerverticalposition = (uint16)best;

  //Remember it for the next change
  trig_keep_target = target;
  trig_keep_valid  = 1;
  trig_keep_ch     = (uint8)ch;
  trig_keep_mag    = s->magnification;
  trig_keep_pos    = (uint16)best;
  trig_keep_trace  = s->traceposition;
  trig_keep_dc     = s->dcoffset;

  //The FPGA gets the level with the next capture (scope_acquire_trace_data), when stopped now
  if(!scopesettings.runstate && !scopesettings.waveviewmode)
    fpga_set_trigger_level();

  //Show the new level: the line and its voltage
  scope_trigger_text_show();
}

//The text red only while the clipped level is still the one set here
static uint32 trig_keep_is_clipped(void)
{
  return(trig_keep_clipped && trig_keep_valid && (trig_keep_pos == scopesettings.triggerverticalposition));
}

void scope_draw_trigger_level_text(int32 ypos)
{
  PCHANNELSETTINGS s = (scopesettings.triggerchannel == 1) ? &scopesettings.channel2 : &scopesettings.channel1;
  PVOLTCALCDATA vcd;
  char  text[24];
  int32 v;

  if(!trig_text_until || ((int32)(timer0_get_ticks() - trig_text_until) >= 0) || (scopesettings.triggerchannel > 1))
    return;

  //v1.01k0: no level text while a trace is dragged with the finger
  if(trig_line_hidden)
    return;

  vcd = (PVOLTCALCDATA)&volt_calc_data[s->magnification][s->displayvoltperdiv];
#if 0     //v1.01f0: the set position in whole pixels
  v   = ((int32)scopesettings.triggerverticalposition - (int32)s->traceposition) * vcd->mul_factor;
#endif
  //v1.01f0: the voltage of the level the FPGA really gets (its display code, in 1/16 pixel above the zero line)
  v   = (int32)(((int64)scope_trigger_level_px16(s) * vcd->mul_factor) >> 4);

  scope_print_value(text, v, vcd->volt_scale, "", s->V_A ? "A" : "V");

  display_set_fg_color(BLACK_COLOR);
#if 0 //v1.01i4: black only under the text, the rest up to the pointer stays see-through
  display_fill_rect(637, ypos, 68, 14);
#endif
  {
    uint32 n = 0;

    while(text[n])
      n++;

    //font_0: 8 pixels per character
    display_fill_rect(638, ypos, (n * 8) + 3, 14);
  }
  display_set_fg_color((scopesettings.triggerchannel == 1) ? CHANNEL2_COLOR : CHANNEL1_COLOR);

  //v1.01i1: Keep trigger level in volts could not reach the voltage on this range
  if(trig_keep_is_clipped())
    display_set_fg_color(RED_COLOR);

  display_set_font(&font_0);
  display_text(640, ypos, text);

  trig_text_shown = 1;
}

//A trigger level change: the text for 1.5 s from now
void scope_trigger_text_show(void)
{
  trig_text_until = timer0_get_ticks() + 1500;

  if(!trig_text_until)
    trig_text_until = 1;
}

//v1.01k0: a trace drag starts: the line and the text of an earlier change end now (not again after the release).
//trig_text_until stays non zero, so scope_trigger_text_tick still removes a text drawn in the roll view
void scope_trigger_text_hide(void)
{
  if(!trig_text_until)
    return;

  trig_text_until = timer0_get_ticks();

  if(!trig_text_until)
    trig_text_until = 1;
}

//Main loop: the text is removed when its time is over. The normal time base draws every pass; the roll (live or a
//saved roll file) only on new columns, so it is drawn again here
void scope_trigger_text_tick(void)
{
  if(!trig_text_shown || !trig_text_until || ((int32)(timer0_get_ticks() - trig_text_until) < 0) || (touchstate != 0))
    return;

  trig_text_until = 0;
  trig_text_shown = 0;

  if(scope_roll_ui())
    scope_roll_ref_moved();
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_calculate_trigger_vertical_position()
{
  //PCHANNELSETTINGS settings;
  int32 position;
    //uint8  displayvoltperdiv;

  //Select the channel based on the current trigger channel
  if(scopesettings.triggerchannel == 0)
  {
    //settings = &scopesettings.channel1;
     position = scopesettings.channel1.triggerverticalposition;  
     //displayvoltperdiv = scopesettings.channel1.displayvoltperdiv;
  }
  else
  {
    //settings = &scopesettings.channel2;
     position = scopesettings.channel2.triggerverticalposition;
     //displayvoltperdiv = scopesettings.channel2.displayvoltperdiv;
  }

//position = position*displayvoltperdiv;
  //Center the trigger level around 0 point
 // position = scopesettings.triggerlevel - 128;

  //Adjust it for the current volt per div setting
//  position = (position * settings->input_calibration[settings->displayvoltperdiv]) >> VOLTAGE_SHIFTER;

  //Add the trace center to it
  //position = settings->traceposition + position;

  //Limit to extremes
  if(position < 0)
  {
    position = 0;
  }
  else if(position > 401)
  {
    position = 401;
  }

  //Set as new position
  scopesettings.triggerverticalposition = position;
}

//----------------------------------------------------------------------------------------------------------------------------------
    
void scope_acquire_trace_data(void)
{
  //v1.00z1: Single / Normal: a capture not done after 100 ms is waiting for its trigger: WAIT
  if(scopesettings.runstate && conv_pending && (scopesettings.triggermode != 0) && !trig_waiting && ((timer0_get_ticks() - conv_start_ticks) > 100))
  {
    trig_waiting = 1;
    scope_run_stop_text();
  }
  else if((!scopesettings.runstate || (scopesettings.triggermode == 0)) && trig_waiting)
  {
    trig_waiting = 0;
    conv_pending = 0;
  }

  uint32 data;
  
  if((scopesettings.runstate)&&(scopesettings.display_data_done)&&(touchstate == 0))//runstate ok
  //if((scopesettings.runstate) && (scopesettings.display_data_done))//runstate ok
  {
    //Set the trigger level
    fpga_set_trigger_level();

    //Write the time base setting to the FPGA
    fpga_set_time_base(scopesettings.timeperdiv); //2.12 move to reset window, 11.3 move to back 1.00p0

    //Sampling with trigger circuit enabled (standard memory mode)
    //if(scopesettings.long_memory) scopesettings.samplemode = 0; else scopesettings.samplemode = 1;

#if 0 //v1.01m0: no Acq gap (Dusan's l9 test: no effect)
    //v1.01l9 (TEMPORARY): Acq gap (diagnostics): at least fpga_acq_gap_ms since the last capture
    fpga_acq_gap_wait();
#endif

    //Start the conversion
    fpga_do_conversion();

    //v1.00z1: for the WAIT display
    conv_pending     = 1;
    conv_start_ticks = timer0_get_ticks();
    
    //Flag conversion in progres
    scopesettings.display_data_done = 0;
    

  }
  
  //Check until conversion done or touch panel active
  if((fpga_done_conversion())&&(scopesettings.runstate)&&(touchstate == 0)) 
  {
    //v1.01l9 (TEMPORARY): the ADC check (0x33) of this capture counted (diagnostics: ERR n / total)
    if(conv_pending)
      fpga_enc_count();

    //v1.00z1: the capture is done: no longer waiting
    conv_pending = 0;

    if(trig_waiting)
    {
      trig_waiting = 0;

      if(scopesettings.triggermode != 1)
        scope_run_stop_text();
    }

    //Check if in single mode
    if(scopesettings.triggermode == 1)
    {
      //Switch to stopped
      scopesettings.runstate = 0;//ok

      //Show this on the screen
      scope_run_stop_text();
      
      //Check in which state the right menu is in
      //Button back to inactive state
      if(scopesettings.rightmenustate == 0) scope_run_stop_button(0);
    }

    //Get trigger point information
    //Later on used to send to the FPGA with command 0x1F
    data = fpga_prepare_for_transfer();

    //Just using the same calculation for every setting solves the frequency calculation error
    //The signal representation still is correct and the trigger point seems to be more valid also
    //The original uses time base dependent processing here, but this seems to do the trick on all ranges
    //The software needs to verify the trigger to make it more stable
       //Check developer mode and show DEV_mode on the screen
    if (dev_mode)
    {
      display_set_fg_color(BLACK_COLOR);
      //Fill the settings background
      display_fill_rect(500, 0, 50, 40);  //x , y , sirka, vyska
      //display_fill_rect(550, 0, 100, 220);  //x , y , sirka, vyska
      display_set_fg_color(WHITE_COLOR);
      display_set_font(&font_2);
      display_decimal(500, 10, data);
    }
    
    if(fpgasettings.fw_FPGA == 1)
    {
      if(data < 750)
      {
        //Less then 750 make it bigger
        data = data + 3345;
      }
      else
      {
        //More then 750 make it smaller
        data = data - 750; 
      }
    }
    
        if(fpgasettings.fw_FPGA == 2) //fpga EF2
    {   
      if(data < (fpgasettings.settriggerpoint/2))
      {
        //data = 6143 - (fpgasettings.settriggerpoint/2) + data;  // 6143
        //v1.00x3: 6143 on the own 0x2000 design, 8191 on 0x2050 (8192 words)
        data = (fpga_memory_words() - 1) - (fpgasettings.settriggerpoint/2) + data;
      }
      else
      {
        data = data - (fpgasettings.settriggerpoint/2);
      }
    }

    if(fpgasettings.fw_FPGA == 3) //fpga AL3
    {
       if(data < (fpgasettings.settriggerpoint/2))
       {
         //Less then 750 make it bigger
         data = 8191 - (fpgasettings.settriggerpoint/2) + data;  // 8191
       }
       else
       {
         //More then 750 make it smaller
         data = data - (fpgasettings.settriggerpoint/2); 
       }   
    }
    
        if(fpgasettings.fw_FPGA == 4) //fpga EP4
    {
       if(data < (fpgasettings.settriggerpoint/2))
       {
         //Less then 750 make it bigger
         data = 8191 - (fpgasettings.settriggerpoint/2) + data;  // 8191
       }
       else
       {
         //More then 750 make it smaller
         data = data - (fpgasettings.settriggerpoint/2); 
       }   
    }
    
    scopesettings.FPGA_trigger_point = data;
    
    //display_decimal(550, 20, data);

/*
      display_text(550, 10, "data"); 
      display_decimal(600, 10, data);
      display_text(550, 20, "timerH"); 
      display_decimal(600, 20, timerH);
      
    */
        
    //if(scopesettings.long_memory) data=10;
   
    //Only need a single count variable for both channels, since they run on the same sample rate
    //This can be changed to a global define
    scopesettings.nofsamples  = fpgasettings.totalsamples/2;//SAMPLES_PER_ADC;//5000
    scopesettings.samplecount = fpgasettings.totalsamples;//SAMPLE_COUNT;//10000

    //Check if channel 1 is enabled
    if(scopesettings.channel1.enable)
    {
      //Get the samples for channel 1
      fpga_read_sample_data(&scopesettings.channel1, data);

      //Check if always 50% trigger is enabled and the trigger is on this channel
      if(scopesettings.alwaystrigger50 && (scopesettings.triggerchannel == 0))
      {
        //Use the channel 1 center value as trigger level  
        scope_do_50_percent_trigger_setup();
      }
    }

    //Check if channel 2 is enabled
    if(scopesettings.channel2.enable)
    {
      //Get the samples for channel 2
      fpga_read_sample_data(&scopesettings.channel2, data);

      //Check if always 50% trigger is enabled and the trigger is on this channel
      if(scopesettings.alwaystrigger50 && scopesettings.triggerchannel)
      {
        //Use the channel 2 center value as trigger level
        scope_do_50_percent_trigger_setup();
      }
    }

    //Need to improve on this for a more stable displaying. On the low sample rate settings it seems to flip between two positions.
    //Determine the trigger position based on the selected trigger channel
    //scope_process_trigger(scopesettings.nofsamples); 
    //v1.00q7: tell the spectrum analyser a new record is there (its averaging adds each record once)
    spectrum_new_record();

    //v1.00t1: and the frequency response sweep (it measures a point on a new record)
    bode_new_record();

    scope_process_trigger(fpgasettings.settriggerpoint); //1500
    //disp_have_trigger = 0;
    
    //flag data displayed, 1-for next conversion ready
    scopesettings.display_data_done = 1; 
    //flag next conversion for long memory mode

    //v1.01d1: a new capture (Live / Watch of the decoder List)
    dec_capture_seq++;
  }
  //Display the trace data
  //v1.01d1: not while the decoder List takes captures for Live (the List is on the screen)
  if(!dec_live_capture)
  scope_display_trace_data();
}

//----------------------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------------------

//v1.01h9: where the record crosses the trigger level between disp_trigger_index and the next sample (0 .. 1, from the
//12 bit codes when there are), and the screen x of that crossing (scope_display_trace_data, -1 not known yet). The
//trigger position pointer is drawn with its tip there, so it meets the level pointer on the trace.
static double disp_trigger_frac = 0.0;     //disp_trigger_x: variables.c

void scope_process_trigger(uint32 count)
{
  uint8  *buffer;
  uint32  index;
  uint32  level = scopesettings.triggerlevel;
  uint32  sample1;
  uint32  sample2;
  uint32  edge = trig_edge_screen();     //v1.01h9: the edge of the record (inverted channel: see trig_edge_fpga)

  //Select the trace buffer to process based on the trigger channel
  if(scopesettings.triggerchannel == 0)
  {
    //Channel 1 buffer
    buffer = (uint8 *)channel1tracebuffer;
  }
  else
  {
    //Channel 2 buffer
    buffer = (uint8 *)channel2tracebuffer;
  }

   disp_have_trigger = 0;
  disp_trigger_frac = 0.0;     //v1.01h9
  
  //Set a starting point for checking on trigger
  //Count is half a sample buffer!!
  index = count - 20;//20 // 6  //10 bolo
  count = 40;   //40 5 20
  
  //Need a better check here, maybe over a wider range of samples
  while(count--)
  {
    sample1 = buffer[index];
    sample2 = buffer[index + 1];//2
    
    //    if(((scopesettings.triggeredge == 0) && (sample1 <= level) && (sample2 > level)) ||
    //   ((scopesettings.triggeredge == 1) && (sample1 > level) && (sample2 <= level)))

    //Trigger edge to rising
#if 0     //v1.01h9: the edge of the setting also on an inverted record
    if(((scopesettings.triggeredge == 0) && (sample1 < level) && (sample2 >= level)) ||
       ((scopesettings.triggeredge == 1) && (sample1 >= level) && (sample2 < level)))
#endif
    if(((edge == 0) && (sample1 < level) && (sample2 >= level)) ||
       ((edge == 1) && (sample1 >= level) && (sample2 < level)))
    //    if(((scopesettings.triggeredge == 0) && (sample1 < level) && (sample2 > level)) ||
    //   ((scopesettings.triggeredge == 1) && (sample1 > level) && (sample2 < level)))  

    {
      //Set the current index as trigger point
      disp_trigger_index = index;

      //v1.01h9: the crossing between the two samples (the line between them meets the level there)
      {
        PCHANNELSETTINGS ts = (scopesettings.triggerchannel == 0) ? &scopesettings.channel1 : &scopesettings.channel2;
        sint8 *f   = acal_frac_for(ts);
        int32  s16a = ((int32)sample1 << 4) + (f ? f[index] : 0);
        int32  s16b = ((int32)sample2 << 4) + (f ? f[index + 1] : 0);
        int32  l16  = (int32)level << 4;

        disp_trigger_frac = 0.0;

        if(s16b != s16a)
          disp_trigger_frac = (double)(l16 - s16a) / (double)(s16b - s16a);

        if(disp_trigger_frac < 0.0)
          disp_trigger_frac = 0.0;
        else if(disp_trigger_frac > 1.0)
          disp_trigger_frac = 1.0;
      }

      //Signal trigger has been found
      disp_have_trigger = 1;

      //Done with checking
      break;
    }

    //Select next sample to check
    //index--;
    index=index+1;//2
  }
  
  if (dev_mode) disp_have_trigger = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d3: ADC core calibration (acal, fpga_control.h). After the old centre search of a channel the zero of core A and
//core B is measured on every range at the final centre, at 2 MSa/s (class GATED, 4 records) and at 200 MSa/s (class
//FULL, 32 records: the offset PWM ripple), in 1/16 code. Then, optionally, the relative gains of the cores from the
//generator pin held low and high (both cores and both classes see the same node, so no voltage has to be known).
//The results go into acal and SD sector 708 only when both channels pass.

static int16  cal_z16_tmp[2][ACAL_CLASSES][2][ACAL_RANGES];
static uint16 cal_gain_tmp[2][ACAL_CLASSES][2];
static int32  cal_step_tmp[2][ACAL_RANGES];          //offset PWM per code (Q20) per channel and range
static uint32 cal_channel_now = 0;                   //the channel scope_do_channel_calibration works on

//v1.01e8: the first reason of a failure in words and the FPGA outlier words at 200 MSa/s (see cal_note)
static char   cal_fail_l1[96], cal_fail_l2[96];
static uint32 cal_outl[4];          //CH1 A, CH1 B, CH2 A, CH2 B

//Mean of core A (m16[0]) and core B (m16[1]) in 1/16 code over convs records at a sample rate, the raw rail codes of
//both added to *clip (the first record after the rate change is not used)
static void cal_measure_cores(uint32 rate, uint32 convs, int32 *m16, uint32 *clip)
{
  uint64 sa = 0, sb = 0, n;
  uint32 i;

  fpga_set_sample_rate(rate);
  fpga_set_time_base(sample_rate_time_per_div[rate]);

  for(i=0;i<=convs;i++)
  {
    fpga_do_conversion();
    while(fpga_done_conversion() == 0);
    fpga_read_sample_data(&calibrationsettings, 100);

    if(i == 0)
      continue;

    //v1.01e8: the words the FPGA found garbled at full rate (the capture timing), per core
    if((rate == 0) && FPGA_IS_153F_PORT())
    {
      uint32 k, c;

      fpga_write_cmd(0x36);
      (void)fpga_read_byte();
      (void)fpga_read_byte();

      for(k = 0; k < 4; k++)
      {
        c  = fpga_read_byte() << 8;
        c |= fpga_read_byte();
        cal_outl[k] += c;
      }
    }

    sa    += fpga_lane_sum[0];
    sb    += fpga_lane_sum[1];
    *clip += fpga_lane_clip[0] + fpga_lane_clip[1];
  }

  n = (uint64)convs * scopesettings.nofsamples;

  if(n == 0)
    n = 1;

  m16[0] = (int32)(((sa * 16) + (n / 2)) / n);
  m16[1] = (int32)(((sb * 16) + (n / 2)) / n);
}

//v1.01e8: the first reason of a failed calibration in words (what, measured vs expected; the tip), shown in a box and
//written into \cal_log.txt at the end; the outlier words of the FPGA (0x36) counted at 200 MSa/s per core

static void cal_note(const char *l1, const char *l2)
{
  if(cal_fail_l1[0])
    return;

  my_strcpy(cal_fail_l1, (char *)l1);
  my_strcpy(cal_fail_l2, (char *)l2);
}

//"CH2 range 3, 200 MSa/s: " into t
static char *cal_where(char *t, uint32 ch, int32 r, int32 fast)
{
  char n[12];

  my_strcpy(t, ch ? "CH2" : "CH1");

  if(r >= 0)
  {
    my_strcat(t, " range ");
    my_uint_to_str(n, (uint32)r);
    my_strcat(t, n);
  }

  if(fast >= 0)
    my_strcat(t, fast ? ", 200 MSa/s" : ", 2 MSa/s");

  my_strcat(t, ": ");
  return(t);
}

//A value in 1/16 code as "128.4"
static void cal_v16(char *t, int32 v16)
{
  char n[12];

  if(v16 < 0)
  {
    my_strcat(t, "-");
    v16 = -v16;
  }

  my_uint_to_str(n, (uint32)(v16 / 16));
  my_strcat(t, n);
  my_strcat(t, ".");
  my_uint_to_str(n, (uint32)(((v16 % 16) * 10) / 16));
  my_strcat(t, n);
}

static void cal_show_fail(const char *text)
{
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(450, 250, 50, 28);
  display_set_fg_color(RED_COLOR);
  display_text(455, 255, (char *)text);
  timer0_delay(1500);
}

//The zeros of both cores on every range at the centre found (dc_calibration_offset of calibrationsettings)
static uint32 cal_measure_zeros(void)
{
  uint32 r, clip = 0, ch = cal_channel_now & 1, flag = 1;
  int32  m16[2], d;
  char   z_l1[96];     //v1.01e8: the first pair of cores too far apart

  z_l1[0] = 0;

  for(r=0;r<ACAL_RANGES;r++)
  {
    calibrationsettings.samplevoltperdiv = r;
    fpga_set_channel_voltperdiv(&calibrationsettings);
    fpga_set_channel_offset(&calibrationsettings);
    timer0_delay(60);

    cal_measure_cores(6, 4, m16, &clip);
    cal_z16_tmp[ch][ACAL_GATED][0][r] = (int16)m16[0];
    cal_z16_tmp[ch][ACAL_GATED][1][r] = (int16)m16[1];
    d = m16[0] - m16[1];

    if((d > (20 * 16)) || (d < -(20 * 16)))
    {
      flag = 0;

      //v1.01e8: the reason in words (the first one)
      if(!z_l1[0])
      {
        cal_where(z_l1, ch, (int32)r, 0);
        my_strcat(z_l1, "core A ");
        cal_v16(z_l1, m16[0]);
        my_strcat(z_l1, ", core B ");
        cal_v16(z_l1, m16[1]);
        my_strcat(z_l1, " (max 20 apart)");
      }
    }

    cal_measure_cores(0, 32, m16, &clip);
    cal_z16_tmp[ch][ACAL_FULL][0][r] = (int16)m16[0];
    cal_z16_tmp[ch][ACAL_FULL][1][r] = (int16)m16[1];
    d = m16[0] - m16[1];

    if((d > (20 * 16)) || (d < -(20 * 16)))
    {
      flag = 0;

      if(!z_l1[0])
      {
        cal_where(z_l1, ch, (int32)r, 1);
        my_strcat(z_l1, "core A ");
        cal_v16(z_l1, m16[0]);
        my_strcat(z_l1, ", core B ");
        cal_v16(z_l1, m16[1]);
        my_strcat(z_l1, " (max 20 apart)");
      }
    }

    cal_step_tmp[ch][r] = ((int32)sampleratedcoffsetstep[0][r] + (int32)sampleratedcoffsetstep[1][r]) / 2;
  }

  //The inputs are open: a rail code means the zero is not where it should be
  if(clip)
    flag = 0;

  if(!flag)
  {
    char   t[96], n[12];
    uint32 bad = cal_outl[ch * 2] + cal_outl[(ch * 2) + 1];

    cal_show_fail("FAIL 3");

    //v1.01e8: garbled words at 200 MSa/s are the capture timing; else the rails, else the cores apart
    if(bad)
    {
      cal_where(t, ch, -1, 1);
      my_uint_to_str(n, bad);
      my_strcat(t, n);
      my_strcat(t, " bad ADC words (capture timing)");
      cal_note(t, "Run the ADC timing calibration, then this one again (AL3 FPGA: CH2 timing)");
    }
    else if(clip)
    {
      cal_where(t, ch, -1, -1);
      my_uint_to_str(n, clip);
      my_strcat(t, n);
      my_strcat(t, " samples at the rails (0 / 255) with open inputs");
      cal_note(t, "Probes off? Noise or a fault of the input stage / ADC of this channel");
    }
    else
      cal_note(z_l1, "The two ADC cores of this channel do not agree: ADC timing calibration, warm up 10 min");
  }

  return(flag);
}

//The FPGA commands of a channel in calibrationsettings, DC coupling
static void cal_select_channel(uint32 ch)
{
  calibrationsettings.voltperdivcommand = ch ? 0x36 : 0x33;
  calibrationsettings.offsetcommand     = ch ? 0x35 : 0x32;
  calibrationsettings.adc1command       = ch ? 0x22 : 0x20;
  calibrationsettings.adc2command       = ch ? 0x23 : 0x21;
  calibrationsettings.couplingcommand   = ch ? 0x37 : 0x34;
  calibrationsettings.coupling          = 0;
  calibrationsettings.tracebuffer       = ch ? (uint8 *)channel2tracebuffer : (uint8 *)channel1tracebuffer;
  fpga_set_channel_coupling(&calibrationsettings);
}

//Both cores at one pin level: m16[class][core]
static void cal_gain_level(uint32 high, uint32 settle, uint32 gconvs, uint32 fconvs, int32 m16[2][2], uint32 *clip)
{
  fpga_cal_pin_level(high);
  timer0_delay(settle);

  cal_measure_cores(6, gconvs, m16[ACAL_GATED], clip);

  if(fconvs)
    cal_measure_cores(0, fconvs, m16[ACAL_FULL], clip);
}

//Gain of one channel (cal_gain_tmp). 1 passed, 0 failed (text shown)
static uint32 cal_gain_channel(uint32 ch)
{
  PCHANNELSETTINGS cs = ch ? &scopesettings.channel2 : &scopesettings.channel1;
  int32  lev[3][2][2], span[2][2], ref, g, d, pwm, mid;
  uint32 r, l, c, k, clip, found = 0;

  cal_select_channel(ch);
  calibrationsettings.dcoffset = 0;

  //The most sensitive range where both levels are inside the ADC range
  for(r=ACAL_RANGES;r>0;)
  {
    r--;

    calibrationsettings.samplevoltperdiv = r;
    calibrationsettings.dc_calibration_offset[r] = cs->dc_calibration_offset[r];
    fpga_set_channel_voltperdiv(&calibrationsettings);
    fpga_set_channel_offset(&calibrationsettings);
    timer0_delay(60);

    clip = 0;
    cal_gain_level(0, 30, 2, 0, lev[0], &clip);
    cal_gain_level(1, 30, 2, 0, lev[1], &clip);

    if(clip)
      continue;

    span[0][0] = ((lev[1][ACAL_GATED][0] + lev[1][ACAL_GATED][1]) - (lev[0][ACAL_GATED][0] + lev[0][ACAL_GATED][1])) / 2;

    if(span[0][0] < (40 * 16))
    {
      char t[96];

      cal_show_fail("NO SIG");
      my_strcat(cal_where(t, ch, (int32)r, -1), "no level change from the generator pin (gain step)");
      cal_note(t, "Probe tip (1X) on the generator pin, ground clip on the scope ground");
      return(0);
    }

    found = 1;
    break;
  }

  if(!found)
  {
    char t[96];

    cal_show_fail("CLIP");
    my_strcat(cal_where(t, ch, -1, -1), "the generator levels clip on every range (gain step)");
    cal_note(t, "Probe set to 1X? Only the generator pin on the tip");
    return(0);
  }

  //The levels symmetric about code 128 (the same steps as the centre search: a higher PWM gives a lower code)
  mid = (lev[0][ACAL_GATED][0] + lev[0][ACAL_GATED][1] + lev[1][ACAL_GATED][0] + lev[1][ACAL_GATED][1]) / 4;
  pwm = (int32)cs->dc_calibration_offset[r] + (int32)(((int64)(mid - 2048) * cal_step_tmp[ch][r]) >> 24);

  if(pwm < 0)
    pwm = 0;
  else if(pwm > 65535)
    pwm = 65535;

  calibrationsettings.dc_calibration_offset[r] = (uint16)pwm;
  fpga_set_channel_offset(&calibrationsettings);
  timer0_delay(60);

  //Low, high, low: a linear drift cancels in the spans
  clip = 0;

  for(l=0;l<3;l++)
    cal_gain_level(l == 1, 30, 8, 32, lev[l], &clip);

  if(clip)
  {
    char t[96];

    cal_show_fail("CLIP");
    my_strcat(cal_where(t, ch, (int32)r, -1), "the levels clip at the centre (gain step)");
    cal_note(t, "Probe set to 1X? Only the generator pin on the tip");
    return(0);
  }

  for(c=0;c<ACAL_CLASSES;c++)
  {
    for(k=0;k<2;k++)
    {
      d = lev[0][c][k] - lev[2][c][k];

      if((d > 24) || (d < -24))
      {
        char t[96];

        cal_show_fail("DRIFT");
        my_strcat(cal_where(t, ch, (int32)r, c ? 1 : 0), "the level drifted during the measurement (gain step)");
        cal_note(t, "Let the scope warm up 10 min, the probe must not move");
        return(0);
      }

      span[c][k] = lev[1][c][k] - ((lev[0][c][k] + lev[2][c][k]) / 2);

      if(span[c][k] < (40 * 16))
      {
        char t[96];

        cal_show_fail("NO SIG");
        my_strcat(cal_where(t, ch, (int32)r, c ? 1 : 0), k ? "core B sees no level change (gain step)" : "core A sees no level change (gain step)");
        cal_note(t, "Probe tip (1X) on the generator pin; else the ADC of this channel");
        return(0);
      }
    }
  }

  //The reference is the mean gated gain of both cores (what the volts calibration was made with)
  ref = (span[ACAL_GATED][0] + span[ACAL_GATED][1]) / 2;

  for(c=0;c<ACAL_CLASSES;c++)
  {
    for(k=0;k<2;k++)
    {
      g = (int32)((((int64)ref << 14) + (span[c][k] / 2)) / span[c][k]);

      //More than 10 % off is no core mismatch
      if((g < 14746) || (g > 18022))
      {
        char t[96], n[12];

        cal_show_fail("GAIN");
        cal_where(t, ch, (int32)r, c ? 1 : 0);
        my_strcat(t, k ? "core B gain " : "core A gain ");
        my_uint_to_str(n, (uint32)((g * 100) >> 14));
        my_strcat(t, n);
        my_strcat(t, " % of the mean (90..110 %)");
        cal_note(t, "The cores of this channel differ: ADC timing calibration, warm up 10 min");
        return(0);
      }

      cal_gain_tmp[ch][c][k] = (uint16)g;
    }
  }

  return(1);
}

//The prompt for the gain step: 1 = start, 0 = skip (also after 60 s without a touch)
static uint32 cal_gain_prompt(void)
{
  uint32 t0, result = 0;

  display_set_destination_buffer(displaybuffertmp);
  display_copy_rect_from_screen(180, 140, 440, 140);

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rounded_rect(180, 140, 440, 140, 3);
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rounded_rect(180, 140, 440, 140, 3);

  display_set_font(&font_3);
  display_set_fg_color(WHITE_COLOR);
  display_text(195, 150, "ADC core gain (optional):");
  display_text(195, 170, "both probe tips (1X) on the generator pin,");
  display_text(195, 190, "ground clips on the scope ground");

  display_set_fg_color(GREEN_COLOR);
  display_fill_rounded_rect(215, 225, 140, 40, 3);
  display_set_fg_color(GREY_COLOR);
  display_fill_rounded_rect(445, 225, 140, 40, 3);

  display_set_fg_color(BLACK_COLOR);
  display_text(262, 237, "Start");
  display_text(497, 237, "Skip");

  tp_i2c_wait_for_touch_release();

  t0 = timer0_get_ticks();

  while((timer0_get_ticks() - t0) < 60000)
  {
    tp_i2c_read_status();

    if(havetouch)
    {
      if((ytouch >= 220) && (ytouch <= 270) && (xtouch >= 210) && (xtouch <= 360))
      {
        result = 1;
        break;
      }

      if((ytouch >= 220) && (ytouch <= 270) && (xtouch >= 440) && (xtouch <= 590))
        break;
    }
  }

  tp_i2c_wait_for_touch_release();

  display_set_source_buffer(displaybuffertmp);
  display_copy_rect_to_screen(180, 140, 440, 140);

  return(result);
}

//The gain step for both channels: 1 measured, 0 failed or skipped (the stored gains stay)
static uint32 cal_gain_step(void)
{
  uint32 ch, ok = 1;

  if(!FPGA_IS_153F_PORT() || !cal_gain_prompt())
    return(0);

  for(ch=0;(ch<2) && ok;ch++)
  {
    display_set_fg_color(DARKGREY_COLOR);
    display_fill_rect(400, 250, 100, 28);
    display_set_font(&font_3);
    display_set_fg_color(ch ? CHANNEL2_COLOR : CHANNEL1_COLOR);
    display_text(409, 255, ch ? "Gain 2.." : "Gain 1..");

    ok = cal_gain_channel(ch);
  }

  //The pin and the couplings as the user has them
  fpga_on_off_generator();
  fpga_set_trigger_channel();
  fpga_set_channel_coupling(&scopesettings.channel1);
  fpga_set_channel_coupling(&scopesettings.channel2);

  return(ok);
}

//Only the acal block of sector 708 (read, change, write): the rest of the sector stays as it is
void scope_save_acal_block(void)
{
  uint16 buffer[256];

  if(sd_card_read(INPUT_CALIBRATION_SECTOR, 1, (uint8 *)buffer) != SD_OK)
    return;

  acal_pack(buffer);
  sd_card_write(INPUT_CALIBRATION_SECTOR, 1, (uint8 *)buffer);
}

uint8  calibration_no_topbar = 0;     //v1.01c2: set while the settings page runs the baseline calibration
uint32 calibration_result = 0;

uint32 scope_do_baseline_calibration(void)
{
  uint32 flag = 1;
  uint32 voltperdiv;
  uint8 backup_invert_ch1;
  uint8 backup_invert_ch2;
  //uint8 backup_samplerate;
  //uint8 backup_timeperdiv; 

  //v1.01d3: no hardware peak detect / Hi-Res while calibrating (the records must be plain samples), no DC shift
  uint8 backup_peak_block = fpga_hw_peak_block;
  uint32 ch, c, k, r;
  uint32 stepok = 1;     //v1.01f1

  fpga_hw_peak_block = 1;

  //v1.01e8: no reason yet, the outlier counts from 0
  cal_fail_l1[0] = 0;
  cal_fail_l2[0] = 0;
  cal_outl[0] = cal_outl[1] = cal_outl[2] = cal_outl[3] = 0;
  calibrationsettings.dcoffset = 0;
  calibrationsettings.invert   = 0;

  //Disable the trigger circuit
  scopesettings.samplemode = 0;

  //Switch back to AUTO trigger mode to avoid lockup in NORMAL or SINGLE mode
  scopesettings.triggermode = 0;
  
  //Show it on the display
  if(!calibration_no_topbar)     //v1.01c2: not over the settings page
  scope_trigger_settings(0);
  
  //Also set the FPGA to the AUTO trigger mode
  fpga_set_trigger_mode();
  
  //Set number of samples
  //This can be changed to a global define
  scopesettings.samplecount = 1000;//SAMPLE_COUNT;
  scopesettings.nofsamples = 500;
  //scopesettings.nofsamples  = SAMPLES_PER_ADC;

  //Send the command for setting the trigger level to the FPGA
  fpga_write_cmd(0x17);
  fpga_write_byte(0);
  
  //Sample rate ant time per div settings backup
  //backup_samplerate = scopesettings.samplerate;
  //backup_timeperdiv = scopesettings.timeperdiv;
  
  //Invert channel settings backup and OFF
  backup_invert_ch1 = scopesettings.channel1.invert;
  backup_invert_ch2 = scopesettings.channel2.invert;
  scopesettings.channel1.invert = 0;
  scopesettings.channel2.invert = 0;
  
  //Set offset to 0
  //v1.01d3: the user's DC offsets come back after the calibration
  int16 backup_dcoffset_ch1 = scopesettings.channel1.dcoffset;
  int16 backup_dcoffset_ch2 = scopesettings.channel2.dcoffset;

  scopesettings.channel1.dcoffset = 0;
  scopesettings.channel2.dcoffset = 0;

  //Clear the compensation values before doing the calibration
  calibrationsettings.adc1compensation = 0;
  calibrationsettings.adc2compensation = 0;

  //Setup for channel 1 calibration
  calibrationsettings.voltperdivcommand = 0x33;
  calibrationsettings.offsetcommand     = 0x32;
  calibrationsettings.adc1command       = 0x20;
  calibrationsettings.adc2command       = 0x21;

  //Use the trace buffer of this channel
  calibrationsettings.tracebuffer = (uint8 *)channel1tracebuffer;
  
  display_set_font(&font_3);
  //Display the text in channel color
  display_set_fg_color(CHANNEL1_COLOR);
  display_text(409, 255, "Ch1....");
  
  //Calibrate this channel
  cal_channel_now = 0;     //v1.01d3
  flag &= scope_do_channel_calibration(); 

  //Check if calibration was successful
  if(flag)
  { 
    //Display the text in channel color
    display_set_fg_color(GREEN_COLOR); 
    display_text(470, 255, "OK");
    timer0_delay(300);
    
    //Copy the results if so
    for(voltperdiv=0;voltperdiv<6;voltperdiv++)
    {
      //For each volt per division setting there is a DC calibration offset
      scopesettings.channel1.dc_calibration_offset[voltperdiv] = calibrationsettings.dc_calibration_offset[voltperdiv];
    }

    //The last one is also for the highest sensitivity setting
    scopesettings.channel1.dc_calibration_offset[6] = scopesettings.channel1.dc_calibration_offset[5];

    //Copy the ADC compensation values
    scopesettings.channel1.adc1compensation = calibrationsettings.adc1compensation;
    scopesettings.channel1.adc2compensation = calibrationsettings.adc2compensation;
  }

  //Setup for channel 2 calibration
  calibrationsettings.voltperdivcommand = 0x36;
  calibrationsettings.offsetcommand     = 0x35;
  calibrationsettings.adc1command       = 0x22;
  calibrationsettings.adc2command       = 0x23;

  //Use the trace buffer of this channel
  calibrationsettings.tracebuffer = (uint8 *)channel2tracebuffer;
  
  //Draw the background in dark grey
  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rect(400, 250, 100, 28);
//  display_fill_rounded_rect(395, 222, 109, 58, 3);
  //Display the text in channel color
  display_set_fg_color(CHANNEL2_COLOR);
  display_text(409, 255, "Ch2....");
  
  //Calibrate this channel
  cal_channel_now = 1;     //v1.01d3
  flag &= scope_do_channel_calibration();

  //Check if calibration was successful
  if(flag)
  { 
    //Display the text in channel color
    display_set_fg_color(GREEN_COLOR); 
    display_text(470, 255, "OK");
    timer0_delay(300);
    
    //Copy the results if so
    for(voltperdiv=0;voltperdiv<6;voltperdiv++)
    {
      //For each volt per division setting there is a DC calibration offset
      scopesettings.channel2.dc_calibration_offset[voltperdiv] = calibrationsettings.dc_calibration_offset[voltperdiv];
    }

    //The last one is also for the highest sensitivity setting
    scopesettings.channel2.dc_calibration_offset[6] = scopesettings.channel2.dc_calibration_offset[5];

    //Copy the ADC compensation values
    scopesettings.channel2.adc1compensation = calibrationsettings.adc1compensation;
    scopesettings.channel2.adc2compensation = calibrationsettings.adc2compensation;
  } 
  
  //v1.01d3: both channels passed: the core zeros (and the centres they were measured at) into acal, then the optional
  //gain step, and the block into sector 708. A failed or skipped gain step keeps the gains measured before.
  if(flag)
  {
    for(ch=0;ch<2;ch++)
    {
      PCHANNELSETTINGS cs = ch ? &scopesettings.channel2 : &scopesettings.channel1;

      for(c=0;c<ACAL_CLASSES;c++)
        for(k=0;k<2;k++)
          for(r=0;r<ACAL_RANGES;r++)
            acal.z16[ch][c][k][r] = cal_z16_tmp[ch][c][k][r];

      for(r=0;r<ACAL_RANGES;r++)
        acal.pwm[ch][r] = cs->dc_calibration_offset[r];

      //v1.01f1: the offset PWM per raw code of every range (measured by the centre search, Q20 -> Q12) for the DC
      //offset shift of the trace, the trigger and the measurements (channel_dc_shift16)
      for(r=0;r<ACAL_RANGES;r++)
      {
        int32 q12 = (cal_step_tmp[ch][r] + 128) >> 8;

        if((q12 >= ACAL_STEP_MIN) && (q12 <= ACAL_STEP_MAX))
          acal.step[ch][r] = (uint16)q12;
        else
        {
          acal.step[ch][r] = 0;
          stepok = 0;
        }
      }
    }

    acal.valid |= ACAL_V_ZERO;

    //v1.01f1: the per range DC offset shift only when every range of both channels has a sane step
    if(stepok)
      acal.valid |= ACAL_V_STEP;
    else
      acal.valid &= ~ACAL_V_STEP;

    cal_fail_l1[0] = 0;     //v1.01e8: the zeros passed: a reason now is of the gain step

    if(cal_gain_step())
    {
      for(ch=0;ch<2;ch++)
        for(c=0;c<ACAL_CLASSES;c++)
          for(k=0;k<2;k++)
            acal.gain[ch][c][k] = cal_gain_tmp[ch][c][k];

      acal.valid |= ACAL_V_GAIN;
    }

    acal.serial++;
    acal_invalidate_tables();
    scope_save_acal_block();
  }

  fpga_hw_peak_block = backup_peak_block;

  //The trace buffers hold calibration records now
  acal_frac_clear();

  //Set a default sample rate and time per division setting
  //scopesettings.timeperdiv = 23;//12
  //scopesettings.samplerate = time_per_div_sample_rate[23];//12
  
  //Restore backup time per div and sample rate
  //scopesettings.timeperdiv = backup_timeperdiv;
  //scopesettings.samplerate = backup_samplerate;
  
  scopesettings.samplecount = fpgasettings.totalsamples;//SAMPLE_COUNT;
  scopesettings.nofsamples = fpgasettings.totalsamples/2;

  //v1.01d3: the DC offsets as the user had them
  scopesettings.channel1.dcoffset = backup_dcoffset_ch1;
  scopesettings.channel2.dcoffset = backup_dcoffset_ch2;

  //Load the normal operation settings back into the FPGA
  fpga_set_channel_voltperdiv(&scopesettings.channel1);
  fpga_set_channel_offset(&scopesettings.channel1);
  fpga_set_channel_voltperdiv(&scopesettings.channel2);
  fpga_set_channel_offset(&scopesettings.channel2);
  fpga_set_sample_rate(scopesettings.samplerate);
  
  //Show the new settings
  if(!calibration_no_topbar)     //v1.01c2: not over the settings page
  scope_acqusition_settings(0);
  
  //Restore invert channel settings
  scopesettings.channel1.invert = backup_invert_ch1;
  scopesettings.channel2.invert = backup_invert_ch2;
  
  //Display the channel menu select buttons and their settings
  if(!calibration_no_topbar)     //v1.01c2: not over the settings page
  {
    scope_channel_settings(&scopesettings.channel1, 0);
    scope_channel_settings(&scopesettings.channel2, 0);
  }
 
  //v1.01e8: the result into \cal_log.txt; a failure (or a failed gain step) explained in a box
  {
    char r1[96];

    my_strcpy(r1, flag ? "Base calibration: OK" : "Base calibration: FAILED");

    if(flag && cal_fail_l1[0])
      my_strcat(r1, " (gain step failed: the gains measured before stay)");

    scope_cal_log("Base calibration", r1, cal_fail_l1, cal_fail_l2);

    if(cal_fail_l1[0])
      scope_msg_box3(flag ? "Base calibration: the gain step failed" : "Base calibration failed", cal_fail_l1, cal_fail_l2,
                     RED_COLOR, RED_COLOR);
  }

  return(flag);
}

//----------------------------------------------------------------------------------------------------------------------------------

#define HIGH_DC_OFFSET   500
#define LOW_DC_OFFSET   1200

uint32 scope_do_channel_calibration(void)
{
  uint32 flag = 1;
  int32  samplerate;
  int32  voltperdiv;
  int32  highaverage;
  int32  lowaverage;
  int32  dcoffsetstep;
  int32  compensationsum = 0;

  //Calibrate for the hardware sensitivity settings
  for(voltperdiv=0;voltperdiv<6;voltperdiv++)
  {
    //Set the to do sensitivity setting in the FPGA
    calibrationsettings.samplevoltperdiv = voltperdiv;
    fpga_set_channel_voltperdiv(&calibrationsettings);

    //Wait 60ms to allow the relays to settle
    timer0_delay(60);//50

    //Start with the first set of averages
    samplerateindex = 0;

    //Do the measurements on two sample rates. 200MSa/s and 50KSa/s
    for(samplerate=0;samplerate<18;samplerate+=11)//ok      //0 a 11  4 a 7   
    {
      //Set the selected sample rate
      fpga_set_sample_rate(samplerate);

      //Set the matching time base
      fpga_set_time_base(sample_rate_time_per_div[samplerate]); // toto je problem?

      //Set the high DC offset in the FPGA (Lower value returns higher ADC reading)
      calibrationsettings.dc_calibration_offset[voltperdiv] = HIGH_DC_OFFSET;
      fpga_set_channel_offset(&calibrationsettings);

      //Wait 30ms before sampling
      timer0_delay(30);//25

      //Start the conversion
      fpga_do_conversion();
      //Wait until conversion done or touch panel active
      while (fpga_done_conversion() == 0);

      //Get the data from a sample run
      fpga_read_sample_data(&calibrationsettings, 100);

      //Need the average as one reading here. Only use ADC1 data
      highaverage = calibrationsettings.adc1rawaverage;

      //Set the low DC offset in the FPGA (Higher value returns lower ADC reading)
      calibrationsettings.dc_calibration_offset[voltperdiv] = LOW_DC_OFFSET;
      fpga_set_channel_offset(&calibrationsettings);

      //Wait 30ms before sampling
      timer0_delay(30);

      //Start the conversion
      fpga_do_conversion();
      //Wait until conversion done or touch panel active
      while (fpga_done_conversion() == 0);

      //Get the data from a sample run
      fpga_read_sample_data(&calibrationsettings, 100);

      //Need the average as another reading here. Only use ADC1 data
      lowaverage = calibrationsettings.adc1rawaverage;

      //Calculate the DC offset step for a single ADC bit change for this volt/div setting
      //Low DC offset minus high DC offset (1200 - 500) = 700. Scaled up for fixed point calculation ==> 700 << 20 = 734003200
#if 0     //v1.01f1: no guard against a channel that does not move (division by zero)
      dcoffsetstep = 734003200 / (highaverage - lowaverage);
#endif
      //v1.01f1: a channel whose reading does not move with the offset (relays, both ends clipped) fails instead of
      //dividing by zero; the step then stays at the usual 3.85 PWM per code so the rest of the loop stays sane
      if((highaverage - lowaverage) > 0)
        dcoffsetstep = 734003200 / (highaverage - lowaverage);
      else
      {
        dcoffsetstep = DC_SHIFT_STEP_DEFAULT_Q20;
        flag = 0;
      }

      //Calculate the average DC offset settings for both the low to center as the high to center readings
      highaverage = HIGH_DC_OFFSET + (((highaverage - 128) * dcoffsetstep) >> 20);
      lowaverage  = LOW_DC_OFFSET  - (((128 - lowaverage) * dcoffsetstep) >> 20);

      //Set the result for this sample rate and volt per division setting
      samplerateaverage[samplerateindex][voltperdiv] = (highaverage + lowaverage) / 2;

      //Save the dc offset step for final calibration after compensation data has been determined
      sampleratedcoffsetstep[samplerateindex][voltperdiv] = dcoffsetstep;

      //Select the next set of sample indexes
      samplerateindex++;
    }
  }

  //Set the sample rate to 2MSa/s
  fpga_set_sample_rate(6);

  //Set the matching time base
  fpga_set_time_base(sample_rate_time_per_div[6]); //2MSa/s ==>  50us/div

  //Average and test the results on a third sample rate
  for(voltperdiv=0;voltperdiv<6;voltperdiv++)
  {
    //Set the average of the two measurements as the DC offset to work with
    calibrationsettings.dc_calibration_offset[voltperdiv] = (samplerateaverage[0][voltperdiv] + samplerateaverage[1][voltperdiv]) / 2;

    //Set the to do sensitivity setting in the FPGA
    calibrationsettings.samplevoltperdiv = voltperdiv;
    fpga_set_channel_voltperdiv(&calibrationsettings);

    //Set the new DC channel offset in the FPGA
    fpga_set_channel_offset(&calibrationsettings);

    //Wait 60ms before sampling
    timer0_delay(60);

    //Start the conversion
    fpga_do_conversion();
    //Wait until conversion done or touch panel active
    while (fpga_done_conversion() == 0);

    //Get the data from a sample run
    fpga_read_sample_data(&calibrationsettings, 100);

    //Check if the average reading is outside allowed range
    if((calibrationsettings.adc1rawaverage < 125) || (calibrationsettings.adc1rawaverage > 131))
    //if((calibrationsettings.adc1rawaverage < 95) || (calibrationsettings.adc1rawaverage > 160))
    {
      //When deviation is more then 3, signal it as a failure
      flag = 0;
      
      //Display the text in red color
      display_set_fg_color(RED_COLOR);
      display_text(455, 255, "FAIL 1");
      timer0_delay(1500);

      //v1.01e8: in words
      {
        char t[96], n[12];

        cal_where(t, cal_channel_now & 1, (int32)voltperdiv, 0);
        my_strcat(t, "centre not found, ADC ");
        my_uint_to_str(n, calibrationsettings.adc1rawaverage);
        my_strcat(t, n);
        my_strcat(t, " (expected 125..131)");
        cal_note(t, "Probes off? The offset / input stage of this channel");
      }
    }

    //Sum the ADC differences
    compensationsum += (calibrationsettings.adc2rawaverage - calibrationsettings.adc1rawaverage);
  }

  //Calculate the average of the ADC difference
  compensationsum /= 6;

  //Split the difference on the two ADC's
  calibrationsettings.adc1compensation = compensationsum / 2;
  calibrationsettings.adc2compensation = -1 * (compensationsum - calibrationsettings.adc1compensation);

  //Check if the found result is within limits
  if((compensationsum < -20) || (compensationsum > 20))
  {
    //Not so clear the flag
    flag = 0;
    
    //Draw the background in dark grey
    display_set_fg_color(DARKGREY_COLOR);
    display_fill_rect(450, 250, 50, 28);
    
    //Display the text in red color
    display_set_fg_color(RED_COLOR);
    display_text(455, 255, "FAIL 2");
    timer0_delay(1500);

    //v1.01e8: in words
    {
      char t[96], n[12];
      int32 cs = compensationsum;

      cal_where(t, cal_channel_now & 1, -1, 0);
      my_strcat(t, "ADC cores differ by ");
      if(cs < 0) { my_strcat(t, "-"); cs = -cs; }
      my_uint_to_str(n, (uint32)cs);
      my_strcat(t, n);
      my_strcat(t, " codes (max 20)");
      cal_note(t, "Run the ADC timing calibration, then this one again");
    }
  }

  //Adjust the center point DC offsets with the found compensation values
  for(voltperdiv=0;voltperdiv<6;voltperdiv++)
  {
    //The DC offset is based on the pre compensated ADC1 reading, so need to adjust with the average DC offset step times the ADC1 compensation value
    calibrationsettings.dc_calibration_offset[voltperdiv] = (int16)calibrationsettings.dc_calibration_offset[voltperdiv] + (((int32)calibrationsettings.adc1compensation * (((int32)sampleratedcoffsetstep[0][voltperdiv] + (int32)sampleratedcoffsetstep[1][voltperdiv]) / 2)) >> 20);
  }

  //v1.01d3: the zeros of both cores per range and clock class at this centre
  if(flag)
    flag = cal_measure_zeros();

  //Return the result of the tests. ZERO (True) if all tests passed
  return(flag);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_input_calibration(void)
{
    int32   voltsCH1 = 1;
    int32   voltsCH2 = 1;
    int32   valueCH1;
    int32   valueCH2;
    
    int32   calibVolt = 0;
    uint8   vic = 0;        //vic - Value Input Calibration
            
    PVOLTCALCDATA vcdCH1;
    PVOLTCALCDATA vcdCH2;
    
    //Clear flag error input calibration
    calibrationfail = 0;
    
    switch (calibrationopen)
      {
      case 3:  //Signal calibration 300mV
            
      //Enable channel 1 & channel 2
      scopesettings.channel1.enable = 1;
      scopesettings.channel2.enable = 1;
      
      //Invert channel mode OFF
      scopesettings.channel1.invert = 0;
      scopesettings.channel2.invert = 0;
    
      //Set the channel to DC coupling ( settings->coupling = 0; )
      scopesettings.channel1.coupling = 0;  //0-DC
      scopesettings.channel2.coupling = 0;  //0-DC
      
      fpga_set_channel_coupling(&scopesettings.channel1);
      fpga_set_channel_coupling(&scopesettings.channel2);
    
      //Set the channel magnification 1x
      scopesettings.channel1.magnification = 1;   
      scopesettings.channel2.magnification = 1;
     
      //Signal calibration 300mV
      calibVolt = 30000;
    
      //choice value input_calibration[X] 5 for 100mV/div
      vic = 5; 
    
      //Set sample 100mV/div ( 5->100mV, 4->200mV, 3->500mV, 2->1V, 1->2.5V, 0->5V )
      scopesettings.channel1.displayvoltperdiv = vic;    
      scopesettings.channel2.displayvoltperdiv = vic;    
     
      //Set offset to 0
      scopesettings.channel1.dcoffset = 0;
      scopesettings.channel2.dcoffset = 0;
      
      //Set fpga samplevoltperdiv = displayvoltperdiv; Set fpga dcoffset
      match_volt_per_div_settings(&scopesettings.channel1);
      match_volt_per_div_settings(&scopesettings.channel2);
      
      //Disable the trigger circuit
      scopesettings.samplemode = 0;

      //Switch back to AUTO trigger mode to avoid lockup in NORMAL or SINGLE mode
      scopesettings.triggermode = 0;
  
      //Show it on the display
      if(!calibration_no_topbar)     //v1.01c2: not over the settings page
      scope_trigger_settings(0);
  
      //Also set the FPGA to the AUTO trigger mode
      fpga_set_trigger_mode();
    
      //Set a default sample rate and time per division setting
      scopesettings.timeperdiv = 20;//9+11 //9 is 500KSa 200us/div 12 is 5MSa/s 20us/div
      scopesettings.samplerate = time_per_div_sample_rate[20];//9+11 200us/div
    
      //Set the new sample rate in the FPGA
      fpga_set_sample_rate(scopesettings.samplerate);
      //Set the new timeperdiv rate in the FPGA
      fpga_set_time_base(scopesettings.timeperdiv);

      //Show the new settings
      if(!calibration_no_topbar)     //v1.01c2
      scope_acqusition_settings(0);
      
      //To make sure the scope will be running after auto set, set the run mode to running
      //scopesettings.runstate = 1;//ok
  
      //Show this on the screen
      //scope_run_stop_text();
      //scope_run_stop_button(0);
    
      break;
      //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
      case 4:    
      //Signal calibration 600mV
      calibVolt = 60000;
      //choice value input_calibration[X]
      vic = 4; 
    
      //Set sample 100mV/div ( 5->100mV, 4->200mV, 3->500mV, 2->1V, 1->2.5V, 0->5V )
      scopesettings.channel1.displayvoltperdiv = vic;    
      scopesettings.channel2.displayvoltperdiv = vic;    
    
      break;
      //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
      case 5:  
      //Signal calibration 1.5V
      calibVolt = 150000;
    
      //choice value input_calibration[X]
      vic = 3; 
    
      //Set sample 100mV/div ( 5->100mV, 4->200mV, 3->500mV, 2->1V, 1->2.5V, 0->5V )
      scopesettings.channel1.displayvoltperdiv = vic;    
      scopesettings.channel2.displayvoltperdiv = vic;    
    
      break;    
      //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
      case 6:  
      //Signal calibration 3V
      calibVolt = 300000;
    
      //choice value input_calibration[X]
      vic = 2; 
    
      //Set sample 100mV/div ( 5->100mV, 4->200mV, 3->500mV, 2->1V, 1->2.5V, 0->5V )
      scopesettings.channel1.displayvoltperdiv = vic;    
      scopesettings.channel2.displayvoltperdiv = vic;    

      break;    
      //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
      case 7:  
      //Signal calibration 7.5V
      calibVolt = 750000;
    
      //choice value input_calibration[X]
      vic = 1; 
    
      //Set sample 100mV/div ( 5->100mV, 4->200mV, 3->500mV, 2->1V, 1->2.5V, 0->5V )
      scopesettings.channel1.displayvoltperdiv = vic;    
      scopesettings.channel2.displayvoltperdiv = vic;    

      break;    
      //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
      case 8:  
      //Signal calibration 15V
      calibVolt = 1500000;
      //calibVolt = 1280000;
    
      //choice value input_calibration[X] 5 for 100mV/div etc.
      vic = 0; 
    
      //Set sample 100mV/div ( 5->100mV, 4->200mV, 3->500mV, 2->1V, 1->2.5V, 0->5V )
      scopesettings.channel1.displayvoltperdiv = vic;    
      scopesettings.channel2.displayvoltperdiv = vic;    
     
      break;   
      //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++    
      default: break; 
    }
    //----------------------------------- FOR ALLL -------------------------------------------  
  
    //Set fpga samplevoltperdiv=displayvoltperdiv; Set fpga dcoffset
    match_volt_per_div_settings(&scopesettings.channel1);
    match_volt_per_div_settings(&scopesettings.channel2);
    
    //Adjust the trigger level to 50% setting
    //scope_do_50_percent_trigger_setup();  //netreba lebo triger off
    
    //Display the channel menu select buttons and their settings
    if(!calibration_no_topbar)     //v1.01c2: not over the settings page
    {
      scope_channel_settings(&scopesettings.channel1, 0);
      scope_channel_settings(&scopesettings.channel2, 0);
    }
    
    
    //Calculate the voltage based on the channel settings
    vcdCH1 = (PVOLTCALCDATA)&volt_calc_data[scopesettings.channel1.magnification][scopesettings.channel1.displayvoltperdiv];
    vcdCH2 = (PVOLTCALCDATA)&volt_calc_data[scopesettings.channel2.magnification][scopesettings.channel2.displayvoltperdiv];
    
    //Start the conversion
    fpga_do_conversion();
    //Wait until conversion done or touch panel active
    while (fpga_done_conversion() == 0);
  
    //Get the data from a sample run
    fpga_read_sample_data(&scopesettings.channel1, 100);
    fpga_read_sample_data(&scopesettings.channel2, 100);
    
    //calculate Vmax
    //valueCH1 = scopesettings.channel1.max-128;
    //valueCH2 = scopesettings.channel2.max-128;
    valueCH1 = scopesettings.channel1.average-128;
    valueCH2 = scopesettings.channel2.average-128;
    //valueCH1 = scopesettings.channel1.center-128;
    //valueCH2 = scopesettings.channel2.center-128;

    //Start default input_calibration value
    scopesettings.channel1.input_calibration[vic] = 3000000;
            
    //modify input_calibration for specify value for CH1
    while (voltsCH1 != calibVolt)   
      {
      scopesettings.channel1.input_calibration[vic]++;
      if (scopesettings.channel1.input_calibration[vic] > 4000000) {calibrationfail = 1;break;}
      voltsCH1 = (valueCH1 * scopesettings.channel1.input_calibration[vic]) >> VOLTAGE_SHIFTER;
      voltsCH1 *= vcdCH1->mul_factor; 
      }
    
    //Start default input_calibration value
    scopesettings.channel2.input_calibration[vic] = 3000000;
    
    //modify input_calibration for specify value for CH2
    while (voltsCH2 != calibVolt) 
      {
      scopesettings.channel2.input_calibration[vic]++;
      if (scopesettings.channel2.input_calibration[vic] > 4000000) {calibrationfail = 1;break;}
      voltsCH2 = (valueCH2 * scopesettings.channel2.input_calibration[vic]) >> VOLTAGE_SHIFTER;
      voltsCH2 *= vcdCH2->mul_factor; 
      }
    
    //For 50mV  is calibration 100mV*2 ( only software calculation )  
    if ( calibrationopen == 3 )
        {
        scopesettings.channel1.input_calibration[6] = scopesettings.channel1.input_calibration[5]*2;  
        scopesettings.channel2.input_calibration[6] = scopesettings.channel2.input_calibration[5]*2; 
        }

    //FAILED - show the calibration FAILED text
    if (calibrationfail) {scope_show_Input_calibration_fail(); calibrationopen = 9;}
        else calibrationopen++;
}

//----------------------------------------------------------------------------------------------------------------------------------

#if 0     //v1.01f0: center with the measurement DC shift (dc_shift_value) and no display DC shift, wrapped in uint32
void scope_do_50_percent_trigger_setup(void)
{
  uint32 center50 = 0;
    
  //Check which channel is the active trigger channel
  if(scopesettings.triggerchannel == 0)
  {
    //Use the channel 1 center value   
    //Get the sample and adjust the data for the correct voltage per div setting
    center50 = ((scopesettings.channel1.center-128) * scopesettings.channel1.input_calibration[scopesettings.channel1.samplevoltperdiv]) >> VOLTAGE_SHIFTER;
    //scopesettings.channel1.triggerverticalposition = center50 + scopesettings.channel1.traceposition;
    
    //scopesettings.channel1.triggerverticalposition = center50 + scopesettings.channel1.traceposition - scopesettings.channel1.dcoffset/2;
    
    scopesettings.channel1.triggerverticalposition = center50 + scopesettings.channel1.traceposition;// + scopesettings.channel1.dcoffset;  
  }
  else if(scopesettings.triggerchannel == 1)
  {
    //Use the channel 2 center value
    //Get the sample and adjust the data for the correct voltage per div setting
    center50 = ((scopesettings.channel2.center-128) * scopesettings.channel2.input_calibration[scopesettings.channel2.samplevoltperdiv]) >> VOLTAGE_SHIFTER;
    scopesettings.channel2.triggerverticalposition = center50 + scopesettings.channel2.traceposition;
  }

  //Set the trigger vertical position position to match the new trigger level
  scope_calculate_trigger_vertical_position();
}
#endif

//v1.01f0: the trigger level on the middle of the signal: the marker on the position where the trace draws the centre
//code of the record (centerDC, the trace buffer codes), with the same conversions as the trace and the trigger level
//(input_calibration, volt/div scaling, DC offset shift incl. x2 on 50 mV/div), so the level is exactly that code.
//Worked out in int32 and limited before it goes into the uint16 position (a centre below the screen gave 401 before).
void scope_do_50_percent_trigger_setup(void)
{
  PCHANNELSETTINGS s;
  int32 position;

  if(scopesettings.triggerchannel == 0)
    s = &scopesettings.channel1;
  else if(scopesettings.triggerchannel == 1)
    s = &scopesettings.channel2;
  else
    return;

#if 0     //v1.01f1: centerDC = (maxDC + minDC) / 2 truncates half a code down (one code = 3.1 mV on 50 mV/div)
  position = fpga_trigger_code_to_position(s, (int32)s->centerDC);
#endif
  //v1.01f1: the middle of the signal rounded to the nearest code: from the 12-bit measurements (their DC offset shift
  //taken off, the trace buffer codes), else from the 8-bit extremes rounded
  {
    const ACALMEAS *m = acal_meas_for(s);
    int32 code;

    if(m)
      code = ((((m->max16 + m->min16) / 2) - channel_dc_shift16(s)) + 8) >> 4;
    else
      code = ((int32)s->maxDC + (int32)s->minDC + 1) / 2;

    if(code < 0)
      code = 0;
    else if(code > 255)
      code = 255;

    position = fpga_trigger_code_to_position(s, code);
  }

  if(position < 0)
    position = 0;
  else if(position > 401)
    position = 401;

  s->triggerverticalposition = (uint16)position;

  //Set the trigger vertical position position to match the new trigger level
  scope_calculate_trigger_vertical_position();
}

//----------------------------------------------------------------------------------------------------------------------------------
static void autosetup_dc_center(PCHANNELSETTINGS settings, int32 target);     //v1.01f1
static int32 autosetup_center_codes(PCHANNELSETTINGS s);                       //v1.01i0

void scope_do_auto_setup(void)
{ 
    if (!scopesettings.new_autosetup) scope_do_auto_setup_old();
    else scope_do_auto_setup_new();
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_do_auto_setup_old(void)
{   
  PCHANNELSETTINGS settings;
  
  register uint32 multiply;

  int32  screentime;
  int32  timeperdiv;
  int32  samplerate = 0;
    
  uint32 flags = 0;
  uint32 voltperdiv;
  uint32 overload = 0;

  uint32 minvpplevel;
  uint32 center1;
  uint32 center2;
#if 0     //v1.01f1: not used any more (autosetup_dc_center)
  uint32 offset;
#endif
  uint32 max;
  uint32 min;    
  uint32 p2pCH1 = 0; 
  uint32 p2pCH2 = 0;
#if 0     //v1.01f1: not used any more (autosetup_dc_center)
  uint32 center;  
#endif
  
  //No need to do auto setup if no channel is enabled
  if((scopesettings.channel1.enable == 0) && (scopesettings.channel2.enable == 0))
  {
    return;
  }
  
  //Disable the trigger circuit
  scopesettings.samplemode = 0;
  
  //Modification on 09-03-2022. Begin
  //Switch back to AUTO trigger mode to avoid lockup in NORMAL or SINGLE mode
  scopesettings.triggermode = 0;
  
  //Show it on the display
  scope_trigger_settings(0);
  
  //Also set the FPGA to the AUTO trigger mode
  fpga_set_trigger_mode();
  
  //To make sure the scope will be running after auto set, set the run mode to running
  scopesettings.runstate = 1;//ok
  
  //Show this on the screen
  scope_run_stop_text();
  scope_run_stop_button(0);
  
  //Set number of samples
  //This can be changed to a global define
  //scopesettings.samplecount = fpgasettings.totalsamples;//SAMPLE_COUNT;
  //scopesettings.nofsamples  = fpgasettings.totalsamples/2;//SAMPLES_PER_ADC;
  
  scopesettings.samplecount = 3000;//SAMPLE_COUNT;
  scopesettings.nofsamples  = 1500;//SAMPLES_PER_ADC;

  //Send the command for setting the trigger level to the FPGA
  //fpga_write_cmd(0x17);
  //fpga_write_byte(0);
  
  //-*************************************************************************************
  
  //Check on which bottom check level needs to be used
  if((scopesettings.channel1.enable) && (scopesettings.channel2.enable))
  {
    //Both channels enabled use lower value??
    minvpplevel = 70; //70
  }
  else
  {
    //Only one channel enabled use this value??
    minvpplevel = 110;//110 130 140 150
  }
  
  //Setup for channel 1 if it is enabled
  if(scopesettings.channel1.enable)
  {
    //Trace offset on low end
    center1 = 200;//200
    scopesettings.channel1.traceposition = 200;
    scopesettings.channel1.dcoffset = 0;
    fpga_set_channel_offset(&scopesettings.channel1);
    
    //Signal channel is enabled and needs to be done
    flags |= 0x01;
  }

  //Setup for channel 2 if it is enabled
  if(scopesettings.channel2.enable)
  {
    //Trace offset on low end
    center2 = 200;//200
    scopesettings.channel2.traceposition = 200;
    scopesettings.channel2.dcoffset = 0;
    fpga_set_channel_offset(&scopesettings.channel2);
    
    //Signal channel is enabled and needs to be done
    flags |= 0x02;
  }

  //-**************************************************************************
  //Select the channel to work with
  if(scopesettings.triggerchannel == 0)
  {
    settings = &scopesettings.channel1;
  }
  else
  {
    settings = &scopesettings.channel2;
  }

  settings->samplevoltperdiv = 0;//0
  //Set the volts per div for this channel
  fpga_set_channel_voltperdiv(settings);
  //Wait 50ms to allow the circuit to settle
  timer0_delay(50);
 
  settings->frequencyvalid = 0;
  //settings->ADoverload = 0;
  overload = 0;
  
  //----------------------------------------------------------------------------
     
  while((!settings->frequencyvalid)&&(!overload))
  {
    for(samplerate=0;samplerate<4;samplerate++)// 6ide do 5ky    //4 do 3
    {
        //Set the selected sample rate
        fpga_set_sample_rate(samplerate_for_autosetup[samplerate]);

        //Set the matching time base
        fpga_set_time_base(sample_rate_time_per_div[samplerate_for_autosetup[samplerate]]);

        settings->ADoverload = 0;
        
        //Start the conversion
        fpga_do_conversion();
        //Wait until conversion done or touch panel active
        while (fpga_done_conversion() == 0);
    
        //Get the data from a sample run
        fpga_read_sample_data(settings, 5);//100
        
        //Check if there is a frequency reading and break the loop if so
        if(settings->frequencyvalid)
        {
        break;
        }
   
        if((settings->samplevoltperdiv < 6)&&(settings->ADoverload == 0)) 
        {
            settings->samplevoltperdiv++;
            //Set the volts per div for this channel
            fpga_set_channel_voltperdiv(settings);
            //Wait 50ms to allow the circuit to settle
            timer0_delay(50);
            //match_volt_per_div_settings(settings);
            //samplerate=0;
        } 
        else 
        {   overload = 1;
            if(settings->ADoverload) {if(settings->samplevoltperdiv > 0)settings->samplevoltperdiv--;fpga_set_channel_voltperdiv(settings);timer0_delay(50);}
            settings->frequencyvalid = 0;
            break;
        }
    }
  }//end while
  
  //Start the conversion
  fpga_do_conversion();
  //Wait until conversion done or touch panel active
  while (fpga_done_conversion() == 0);
  
  //Get the data from a sample run
  fpga_read_sample_data(settings, 5);//100
  
  //When there is a frequency reading determine the needed time per division setting
  if(settings->frequencyvalid)
  {
    //Can't use the frequency here since it is based on the scopesettings.samplerate variable, which is not used here
    //Calculate the time in nanoseconds for getting three periods on the screen
    //screentime = (float)settings->periodtime * sample_time_converters[samplerate_for_autosetup[samplerate]];
    screentime = (float)((uint64)settings->periodtime << 4) * sample_time_converters[samplerate_for_autosetup[samplerate]];
    //screentime = (float)((uint64)settings->periodtime << 20) * sample_time_converters[samplerate_for_autosetup[samplerate]];

    //Match the found time to the nearest time per division setting
    for(timeperdiv=0;timeperdiv<24;timeperdiv++)
    {
      //When the found time is higher than the selected time per division quit the search
      if(screentime > time_per_div_matching[timeperdiv])
      {
        break;
      }
    }

    //Check if not on the first setting
    if(timeperdiv)
    {
      //If so take one of to get to the right one to use. Also ensures not selecting a non existing setting if none found
      timeperdiv--;
    }

    //Select the found time per division
    scopesettings.timeperdiv = timeperdiv+11;
    //if (scopesettings.samplecount == 15000)scopesettings.samplerate = time_per_div_sample_rate_15k[timeperdiv+11]; 
     // else 
        scopesettings.samplerate = time_per_div_sample_rate[timeperdiv+11];
  }
  else
  {
    //Set a default sample rate and time per division setting
    scopesettings.timeperdiv = 23;//12
    scopesettings.samplerate = time_per_div_sample_rate[23];//12
  }
  
  //Set the new sample rate in the FPGA
  fpga_set_sample_rate(scopesettings.samplerate);

  //Show the new settings
  scope_acqusition_settings(0);

//-------------------------------------------------------------------------------------------------------------------------  
     
   //Walk through the sensitivity settings until enabled channels are done
  for(voltperdiv=0;voltperdiv<6 && flags!=0;voltperdiv++)
  {     
    //Check if channel still needs to be done
    if(flags & 0x01)
    {
      //Set the current sensitivity
      scopesettings.channel1.displayvoltperdiv = voltperdiv;
      match_volt_per_div_settings(&scopesettings.channel1);
    }
    
    //Check if channel still needs to be done
    if(flags & 0x02)
    {
      //Set the current sensitivity
      scopesettings.channel2.displayvoltperdiv = voltperdiv;
      match_volt_per_div_settings(&scopesettings.channel2);
    }
    
    
  //-********************************************************************************************
    //Reset ADoverload flag(flags);
    scopesettings.channel1.ADoverload = 0;
    scopesettings.channel2.ADoverload = 0;
      
    //Start the conversion
    fpga_do_conversion();
    //Wait until conversion done or touch panel active
    while (fpga_done_conversion() == 0);
    //---------------- CH1 ---------------------------------------------------
    //Get the data from a sample run
    fpga_read_sample_data(&scopesettings.channel1, 5);//100
    fpga_read_sample_data(&scopesettings.channel2, 5);//100
    
    //Check the channel data if not yet done
    if(flags & 0x01)
    {
    settings = &scopesettings.channel1;
    
    multiply=(settings->input_calibration[settings->samplevoltperdiv]);//*(settings->dc_shift_center)/100; ;
    
    //Get the sample and adjust the data  
    max = ((settings->maxDC * multiply ) >> VOLTAGE_SHIFTER);//3289650
    //center = ((settings->center * multiply ) >> VOLTAGE_SHIFTER);//3289650
    min = ((settings->minDC * multiply ) >> VOLTAGE_SHIFTER);//3289650
    p2pCH1 = ((settings->peakpeakDC * multiply ) >> VOLTAGE_SHIFTER);//3289650
    /*
        //Get the sample and adjust the data  
    max = settings->maxAS;//3289650
    //center = ((settings->center * multiply ) >> VOLTAGE_SHIFTER);//3289650
    min = settings->minAS;//3289650
    p2pCH1 = settings->peakpeakAS;//3289650
    */
    
    
      //Check if signal in good range 
      if((max >= 391) || (min < 60) || (p2pCH1 > minvpplevel))//301 100 391-60
      { //When signal in range stop scanning the channel
        if (settings->ADoverload) 
            {
            if(settings->samplevoltperdiv > 0)settings->samplevoltperdiv--;
            match_volt_per_div_settings(settings);
            }
        
        flags &= 0x2;
      }
    }    

    //Check the channel data if not yet done
    if(flags & 0x02)
    {   
    settings = &scopesettings.channel2;
    
    multiply=(settings->input_calibration[settings->samplevoltperdiv]);
    //multiply = 3289650;
    //Get the sample and adjust the data
    max = (settings->maxDC * multiply ) >> VOLTAGE_SHIFTER;//3289650
    //center = ((settings->center) * multiply ) >> VOLTAGE_SHIFTER;//3289650
    min = (settings->minDC * multiply ) >> VOLTAGE_SHIFTER;//3289650
    p2pCH2 = (settings->peakpeakDC * multiply ) >> VOLTAGE_SHIFTER;//3289650
    
      //Check if signal in good range 
      if((max >= 391) || (min < 60) || (p2pCH2 > minvpplevel)) 
      {
        //When signal in range stop scanning the channel
         if (settings->ADoverload) 
            {
            if(settings->samplevoltperdiv > 0)settings->samplevoltperdiv--;
            match_volt_per_div_settings(settings);
            }
         flags &= 0x1;
      }
    }    
  }
  
  //Start the conversion
  fpga_do_conversion();
  //Wait until conversion done or touch panel active
  while (fpga_done_conversion() == 0);
  
  //--------------------------- CH1 --------------------------------------------
  
  //Get the data from a sample run
  fpga_read_sample_data(&scopesettings.channel1, 5);//100
  fpga_read_sample_data(&scopesettings.channel2, 5);//100

   
  //Check if channel enabled
  if(scopesettings.channel1.enable)
  {
    settings = &scopesettings.channel1;
      
    //Check if on fore last sensitivity still not done
    if(flags & 0x01)
    {
      //Switch to last sensitivity if so
      settings->displayvoltperdiv = 6;
      match_volt_per_div_settings(&scopesettings.channel1);
    }
    
   //If DC mode calculate to offset
   if(!settings->coupling)
   {
    
    //multiply=(settings->input_calibration[settings->samplevoltperdiv]);
    //center = (((settings->centerAS) * multiply ) >> VOLTAGE_SHIFTER);//3289650
#if 0     //v1.01f1: +73 mixed codes and pixels (one pixel off), dc_shift_center instead of the range's scale (x2 off on
          //50 mV/div), invert clamps through the uint16 (399 instead of 0, no limit above 399)
    center = settings->centerDC+73;
    //center= (center*settings->dc_shift_center)/100; 
    //center= (center+73); 
     

    //Adjust the center line based on targeted center
    if(center < center1)
    {
      //Calculate a new trace offset
      //settings->traceposition += ((center1 - center)*112)/100;  //120 mensie cislo posuva hore priebeh
      settings->traceposition += ((center1 - center)*(settings->dc_shift_center))/100;  //120 mensie cislo posuva hore priebeh
      //settings->traceposition += ((center1 - center)-(settings->dc_shift_center));  //120 mensie cislo posuva hore priebeh
      //settings->traceposition += (center1 - center);  //120 mensie cislo posuva hore priebeh
      
      //Make sure it is not out of range
      if(settings->traceposition > 399)//385
      {
          settings->traceposition = 399;
      }
    }
    else
    {//kladny offset
      //Calculate the needed offset
      //offset = ((center - center1)*112)/100;    //110
      offset = ((center - center1)*settings->dc_shift_center)/100;    //110
      //offset = ((center - center1)-settings->dc_shift_center);    //110
      //offset = (center - center1);    //110
       
      //Check if current setting large enough to subtract the offset
      if(settings->traceposition > offset)
      {
          //Take of the found offset
          settings->traceposition -= offset;
      }
      else
      {
          //Limit on zero
          settings->traceposition = 0;
      }
    }
    
    //Write the new offset to the FPGA
    settings->dcoffset = (center1 - (settings->traceposition))*2;
#endif
    //v1.01f1: offset PWM and trace position from the signal middle in codes (autosetup_dc_center)
    autosetup_dc_center(settings, center1);
   }//end dc copuling 
  }//end channel1 enable
  
  //--------------------------------- CH2 --------------------------------------
  //Check if channel enabled
  if(scopesettings.channel2.enable)
  {
    settings = &scopesettings.channel2;
    
    //Check if on fore last sensitivity still not done
    if(flags & 0x02)
    {
      //Switch to last sensitivity if so
      settings->displayvoltperdiv = 6;
      match_volt_per_div_settings(&scopesettings.channel2);
    }
    
    //multiply=(settings->input_calibration[settings->samplevoltperdiv]);
    //center = ((settings->center) * multiply ) >> VOLTAGE_SHIFTER;//3289650
#if 0     //v1.01f1: +73 mixed codes and pixels (one pixel off), dc_shift_center instead of the range's scale (x2 off on
          //50 mV/div), invert clamps through the uint16 (399 instead of 0, no limit above 399)
    center = settings->centerDC+73;

   //If DC mode calculate to offset
   if(!settings->coupling)
   {
    //Adjust the center line based on targeted center
    if(center < center2)
    {
        //Calculate a new trace offset
        //settings->traceposition += ((center2 - center)*112)/100;
        settings->traceposition += ((center2 - center)*settings->dc_shift_center)/100;
      
        //Make sure it is not out of range
        if(settings->traceposition > 399)//385
        {
            settings->traceposition = 399;
        }
    }
    else
    {
      //Calculate the needed offset
      //offset = ((center - center2)*112)/100;
      offset = ((center - center2)*settings->dc_shift_center)/100;
       
      //Check if current setting large enough to subtract the offset
      if(settings->traceposition > offset)
      {
          //Take of the found offset
          settings->traceposition -= offset;
      }
      else
      {
          //Limit on zero
          settings->traceposition = 0;
      }
    }
    
    //Write the new offset to the FPGA
    settings->dcoffset = (center2 - (settings->traceposition))*2;
#endif
   //If DC mode calculate to offset
   if(!settings->coupling)
   {
    //v1.01f1: offset PWM and trace position from the signal middle in codes (autosetup_dc_center)
    autosetup_dc_center(settings, center2);
   }//end dc copuling 
  }//end channel2 enable
  
//--------------------------- End CH1 & CH2 ------------------------------------
  
  //Check on which bottom check level needs to be used
  if((scopesettings.channel1.enable) && (scopesettings.channel2.enable))
  {
      if ((scopesettings.channel1.traceposition + 100 ) < 399) scopesettings.channel1.traceposition += 100;
      if ((scopesettings.channel2.traceposition - 100 ) > 0)   scopesettings.channel2.traceposition -= 100;
      
      //scopesettings.channel1.traceposition = 399-copesettings.channel1.traceposition ;
      //scopesettings.channel1.traceposition = 399-copesettings.channel1.traceposition ;
      
      //while ((scopesettings.channel1.traceposition+p2pCH1)<299) scopesettings.channel1.traceposition++;
      //while ((scopesettings.channel2.traceposition-p2pCH2)>0)   scopesettings.channel2.traceposition--;
      
      
      //if ((scopesettings.channel1.traceposition + p2pCH1 ) < 399) scopesettings.channel1.traceposition += p2pCH1;
      //if ((scopesettings.channel2.traceposition - p2pCH2 ) > 0)   scopesettings.channel2.traceposition -= p2pCH2;
      
      
      //if ((scopesettings.channel1.traceposition + minvpplevel ) < 399) scopesettings.channel1.traceposition += minvpplevel;
      //if ((scopesettings.channel2.traceposition - minvpplevel ) > 0)   scopesettings.channel2.traceposition -= minvpplevel;
  }
  
  //If AC mode set to offset to zero
  //if(scopesettings.channel1.coupling) scopesettings.channel1.dcoffset = 0;  //1-AC
  //if(scopesettings.channel2.coupling) scopesettings.channel2.dcoffset = 0;  //1-AC
  
  //Write the new offset to the FPGA
  fpga_set_channel_offset(&scopesettings.channel1);
  fpga_set_channel_offset(&scopesettings.channel2);
  
  //Display the new channel setting
  scope_channel_settings(&scopesettings.channel1, 0);
  scope_channel_settings(&scopesettings.channel2, 0);
  
  //Show it on the display
  scope_trigger_settings(0);
  
  //Also set the FPGA to the AUTO trigger mode
  fpga_set_trigger_mode();
  
  //Adjust the trigger level to 50% setting
  scope_do_50_percent_trigger_setup();
  
}

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------

//v1.00y8: AUTO SET measurement of both channels from two records: at the current sample rate and at 200 kSa/s
//(1500 samples = 7.5 ms, one period of a signal from 133 Hz, a sample every 5 us). A record at the fast rate alone
//(5 MSa/s: 300 us) held no pulse of a slow narrow pulse signal in about 2 of 3 tries (1 kHz, 1 %: 10 us in 1 ms), so
//the range search saw only the DC level. The min / max, swing, centre and overload of both records are combined.
#define AUTOSETUP_SLOW_RATE   9     //200 kSa/s

//v1.01f1: auto setup with DC coupling: the offset PWM (dcoffset) that moves the middle of the signal (centerDC) to the
//middle of the ADC range, and the trace position that puts the signal middle on the target height. The DC offset shift
//comes from channel_dc_offset_for_codes / channel_dc_shift_px (the calibrated step of the range, else dc_shift_value /
//dc_shift_size), so trace, trigger and measurements agree on every range incl. 50 mV/div. Invert: the record is
//255 - raw, the PWM moves the raw codes (the sign of the shift on the screen is not changed here).
static void autosetup_dc_center(PCHANNELSETTINGS settings, int32 target)
{
  int32 dcode, tp;

#if 0     //v1.01h9: the shift had the same sign with invert, now channel_dc_offset_for_codes takes the invert sense
  if(settings->invert)
    dcode = 127 - (int32)settings->centerDC;
  else
    dcode = (int32)settings->centerDC - 128;
#endif
  //v1.01h9: the record is 256 - code with invert, the middle of the ADC range is code 128 in both cases
#if 0     //v1.01i0: + the DC offset the range search already set (the record is measured with it)
  dcode = (int32)settings->centerDC - 128;
#endif
  dcode = autosetup_center_codes(settings);     //v1.01i0

  settings->dcoffset = (int16)channel_dc_offset_for_codes(settings, dcode);

  tp = target - channel_dc_shift_px(settings);

  if(tp < 0)
    tp = 0;
  else if(tp > 399)
    tp = 399;

  settings->traceposition = (uint16)tp;
}

static void autosetup_read_two_rates(void)
{
  uint32 max1, min1, max2, min2;
  uint8  ov1, ov2;

  //The current rate
  fpga_do_conversion();
  while (fpga_done_conversion() == 0);
  fpga_read_sample_data(&scopesettings.channel1, 5);
  fpga_read_sample_data(&scopesettings.channel2, 5);

  max1 = scopesettings.channel1.maxDC;  min1 = scopesettings.channel1.minDC;  ov1 = scopesettings.channel1.ADoverload;
  max2 = scopesettings.channel2.maxDC;  min2 = scopesettings.channel2.minDC;  ov2 = scopesettings.channel2.ADoverload;

  //200 kSa/s (not when that is the current rate)
  if(scopesettings.samplerate != AUTOSETUP_SLOW_RATE)
  {
    fpga_set_sample_rate(AUTOSETUP_SLOW_RATE);
    fpga_set_time_base(sample_rate_time_per_div[AUTOSETUP_SLOW_RATE]);
    fpga_do_conversion();
    while (fpga_done_conversion() == 0);
    fpga_read_sample_data(&scopesettings.channel1, 5);
    fpga_read_sample_data(&scopesettings.channel2, 5);

    //Back to the current rate
    fpga_set_sample_rate(scopesettings.samplerate);
    fpga_set_time_base(scopesettings.timeperdiv);

    if(scopesettings.channel1.maxDC > max1) max1 = scopesettings.channel1.maxDC;
    if(scopesettings.channel1.minDC < min1) min1 = scopesettings.channel1.minDC;
    if(scopesettings.channel2.maxDC > max2) max2 = scopesettings.channel2.maxDC;
    if(scopesettings.channel2.minDC < min2) min2 = scopesettings.channel2.minDC;

    ov1 |= scopesettings.channel1.ADoverload;
    ov2 |= scopesettings.channel2.ADoverload;
  }

  scopesettings.channel1.maxDC      = max1;
  scopesettings.channel1.minDC      = min1;
  scopesettings.channel1.peakpeakDC = max1 - min1;
  scopesettings.channel1.centerDC   = (max1 + min1) / 2;
  scopesettings.channel1.ADoverload = ov1;

  scopesettings.channel2.maxDC      = max2;
  scopesettings.channel2.minDC      = min2;
  scopesettings.channel2.peakpeakDC = max2 - min2;
  scopesettings.channel2.centerDC   = (max2 + min2) / 2;
  scopesettings.channel2.ADoverload = ov2;
}

//v1.01i0: range search of the auto setup. The old search stopped on the first range where the signal had more than
//110 px (2.2 div, 70 px with two channels), so 3 Vpp ended on 1 V/div (3 div) although 500 mV/div (6 div) fits. Now
//the finest range where the signal still fits: the search goes on while the peak to peak on the next range (the ratio
//of the two ranges) stays within AUTOSETUP_TARGET_1CH (one channel) / AUTOSETUP_TARGET_2CH px. With DC coupling the
//offset PWM moves the middle of the signal to the middle of the ADC range before every next range is measured (a
//signal with a DC part does not clip the ADC there); the search stops when the next range would leave the ADC range
//(offset limit +-127 codes). An overload steps one range back as before.
#define AUTOSETUP_TARGET_1CH   300     //6 divisions of 50 px
#define AUTOSETUP_TARGET_2CH   175     //3.5 divisions

//Range r -> r + 1 (5 V .. 50 mV/div) in tenths: the pixels per volt grow by this
static const uint8 autosetup_ratio10[6] = { 20, 25, 20, 25, 20, 20 };

//The middle of the signal above the middle of the ADC range in codes of the current range, without the DC offset
static int32 autosetup_center_codes(PCHANNELSETTINGS s)
{
  return((int32)s->centerDC - 128 + ((channel_dc_shift16(s) + 8) >> 4));
}

//1 when the channel's search is done on its current range (an overload stepped one range back); else *dnext = the DC
//offset (codes of the next range) that centres the signal there
static uint32 autosetup_range_done(PCHANNELSETTINGS s, int32 target, int32 *dnext)
{
  uint32 r = s->displayvoltperdiv;
  int32  p2p, next, crat, dn, half, lim;

  if(s->ADoverload)
  {
    if(s->displayvoltperdiv > 0)
      s->displayvoltperdiv--;

    match_volt_per_div_settings(s);
    return(1);
  }

  if(r >= 6)
    return(1);

  p2p  = (int32)(((int64)s->peakpeakDC * s->input_calibration[s->samplevoltperdiv]) >> VOLTAGE_SHIFTER);
  next = (p2p * autosetup_ratio10[r]) / 10;

  if(next > target)
    return(1);

  //The codes grow only when the hardware range changes (50 mV/div is the 100 mV/div range shown twice as large)
  crat = (r == 5) ? 10 : autosetup_ratio10[r];
  dn   = (autosetup_center_codes(s) * crat) / 10;
  half = (((int32)s->peakpeakDC * crat) / 10) / 2;

  //What the offset can not take off stays in the ADC range (AC: no offset)
  lim = s->coupling ? 0 : 127;

  if(dn > lim)
    lim = dn - lim;
  else if(dn < -lim)
    lim = -dn - lim;
  else
    lim = 0;

  if((lim + half) > 120)
    return(1);

  *dnext = s->coupling ? 0 : dn;
  return(0);
}

//The DC offset for the next range of the search (DC coupling only; AC keeps 0)
static void autosetup_search_offset(PCHANNELSETTINGS s, int32 codes)
{
  if(s->coupling)
    return;

  if(codes > 127)  codes = 127;
  if(codes < -127) codes = -127;

  s->dcoffset = (int16)channel_dc_offset_for_codes(s, codes);
  fpga_set_channel_offset(s);
}

void scope_do_auto_setup_new(void)
{
  PCHANNELSETTINGS settings;
  
#if 0     //v1.01i0: not used any more (autosetup_range_done)
  register uint32 multiply;
#endif

  int32  screentime;
  int32  timeperdiv;
  int32  samplerate = 0;
    
  uint32 flags = 0;
  uint32 voltperdiv;
  //uint32 overload = 0;

#if 0     //v1.01i0: not used any more (target)
  uint32 minvpplevel;
#endif
uint32 center1;
  uint32 center2;
#if 0     //v1.01f1: not used any more (autosetup_dc_center)
  uint32 offset;
#endif
#if 0     //v1.01i0: not used any more (autosetup_range_done)
  uint32 max;
  uint32 min;
  uint32 p2pCH1 = 0;
  uint32 p2pCH2 = 0;
#endif
int32  dnext[2] = { 0, 0 };     //v1.01i0: DC offset (codes) for the next range of the search
  int32  target;                  //v1.01i0: peak to peak limit in px
#if 0     //v1.01f1: not used any more (autosetup_dc_center)
  uint32 center;  
#endif
  
  //No need to do auto setup if no channel is enabled
  if((scopesettings.channel1.enable == 0) && (scopesettings.channel2.enable == 0))
  {
    return;
  }
  
  //v1.00y7: no hardware peak detect while measuring (its min / max words would double the zero crossings)
  fpga_hw_peak_block = 1;

  //Disable the trigger circuit
  scopesettings.samplemode = 0;
  
  //Modification on 09-03-2022. Begin
  //Switch back to AUTO trigger mode to avoid lockup in NORMAL or SINGLE mode
  scopesettings.triggermode = 0;
  
  //Show it on the display
  scope_trigger_settings(0);
  
  //Also set the FPGA to the AUTO trigger mode
  fpga_set_trigger_mode();
  
  //To make sure the scope will be running after auto set, set the run mode to running
  scopesettings.runstate = 1;//ok
  
  //Show this on the screen
  scope_run_stop_text();
  scope_run_stop_button(0);
  
  //Set number of samples
  //This can be changed to a global define
  //scopesettings.samplecount = fpgasettings.totalsamples;//SAMPLE_COUNT;
  //scopesettings.nofsamples  = fpgasettings.totalsamples/2;//SAMPLES_PER_ADC;
  
  scopesettings.samplecount = 3000;//SAMPLE_COUNT;
  scopesettings.nofsamples  = 1500;//SAMPLES_PER_ADC;

  //Send the command for setting the trigger level to the FPGA
  //fpga_write_cmd(0x17);
  //fpga_write_byte(0);
  if (scopesettings.timeperdiv < 14)
  {
  scopesettings.timeperdiv = 23;//12
  scopesettings.samplerate = time_per_div_sample_rate[23];//12
  }
  
  //Set the new sample rate in the FPGA
  fpga_set_sample_rate(scopesettings.samplerate);
  
  //-*************************************************************************************
  
#if 0     //v1.01i0: the stop level of the old search, now target
  //Check on which bottom check level needs to be used
  if((scopesettings.channel1.enable) && (scopesettings.channel2.enable))
  {
    //Both channels enabled use lower value??
    minvpplevel = 70; 
  }
  else
  {
    //Only one channel enabled use this value??
    minvpplevel = 110;//110 130
  }
#endif

  //v1.01i0
  target = ((scopesettings.channel1.enable) && (scopesettings.channel2.enable)) ? AUTOSETUP_TARGET_2CH : AUTOSETUP_TARGET_1CH;

  //Setup for channel 1 if it is enabled
  if(scopesettings.channel1.enable)
  {
    //Trace offset on low end
    center1 = 200;//200;
    scopesettings.channel1.traceposition = 200;
    scopesettings.channel1.dcoffset = 0;
    fpga_set_channel_offset(&scopesettings.channel1);
    
    //Signal channel is enabled and needs to be done
    flags |= 0x01;
  }

  //Setup for channel 2 if it is enabled
  if(scopesettings.channel2.enable)
  {
    //Trace offset on low end
    center2 = 200;//200;
    scopesettings.channel2.traceposition = 200;
    scopesettings.channel2.dcoffset = 0;
    fpga_set_channel_offset(&scopesettings.channel2);
    
    //Signal channel is enabled and needs to be done
    flags |= 0x02;
  }

  //-********************************************************* 
   //Walk through the sensitivity settings until enabled channels are done
  for(voltperdiv=0;voltperdiv<6 && flags!=0;voltperdiv++)
  {
    //Check if channel still needs to be done
    if(flags & 0x01)
    {
      //Set the current sensitivity
      scopesettings.channel1.displayvoltperdiv = voltperdiv;
      match_volt_per_div_settings(&scopesettings.channel1);
      autosetup_search_offset(&scopesettings.channel1, dnext[0]);     //v1.01i0
    }

    //Check if channel still needs to be done
    if(flags & 0x02)
    {
      //Set the current sensitivity
      scopesettings.channel2.displayvoltperdiv = voltperdiv;
      match_volt_per_div_settings(&scopesettings.channel2);
      autosetup_search_offset(&scopesettings.channel2, dnext[1]);     //v1.01i0
    }

    //v1.01i0: the offset PWM settles (match_volt_per_div_settings waited before it was set)
    if(voltperdiv > 0)
      timer0_delay(50);

    
  //-********************************************************************************************
    //Reset ADoverload flag(flags);
    scopesettings.channel1.ADoverload = 0;
    scopesettings.channel2.ADoverload = 0;
      
    //Start the conversion
    //fpga_do_conversion();
    //Wait until conversion done or touch panel active
    //while (fpga_done_conversion() == 0);
    //---------------- CH1 ---------------------------------------------------
    //Get the data from a sample run
    //fpga_read_sample_data(&scopesettings.channel1, 5);//100
    //fpga_read_sample_data(&scopesettings.channel2, 5);//100
    //v1.00y8: records at the current rate and at 200 kSa/s, min / max of both (a narrow pulse of a slow signal)
    autosetup_read_two_rates();
    
    //v1.01i0: the finest range where the signal fits (autosetup_range_done)
    if((flags & 0x01) && autosetup_range_done(&scopesettings.channel1, target, &dnext[0]))
      flags &= 0x2;

    if((flags & 0x02) && autosetup_range_done(&scopesettings.channel2, target, &dnext[1]))
      flags &= 0x1;

#if 0     //v1.01i0: stopped at 2.2 div (110 px, two channels 70 px) or at the edge of the ADC window with offset 0
    //Check the channel data if not yet done
    if(flags & 0x01)
    {
    settings = &scopesettings.channel1;

    multiply=(settings->input_calibration[settings->samplevoltperdiv]);

    //Get the sample and adjust the data
    max = (settings->maxDC * multiply ) >> VOLTAGE_SHIFTER;//3289650
    //center = (settings->center * multiply ) >> VOLTAGE_SHIFTER;//3289650
    min = (settings->minDC * multiply ) >> VOLTAGE_SHIFTER;//3289650
    p2pCH1 = (settings->peakpeakDC * multiply ) >> VOLTAGE_SHIFTER;//3289650

      //Check if signal in good range
      if((max >= 391) || (min < 60) || (p2pCH1 > minvpplevel))//301 100
      { //When signal in range stop scanning the channel
        //v1.00y7: one range back on an overload. The old line lowered samplevoltperdiv, which
        //match_volt_per_div_settings() set back to displayvoltperdiv at once, so nothing changed
        if (settings->ADoverload) 
            {
            //if(settings->samplevoltperdiv > 0)settings->samplevoltperdiv--;
            if(settings->displayvoltperdiv > 0) settings->displayvoltperdiv--;
            match_volt_per_div_settings(settings);
            }
        
        flags &= 0x2;
      }
    }    

    //Check the channel data if not yet done
    if(flags & 0x02)
    {   
    settings = &scopesettings.channel2;
    
    multiply=(settings->input_calibration[settings->samplevoltperdiv]);
    
    //Get the sample and adjust the data
    max = (settings->maxDC * multiply ) >> VOLTAGE_SHIFTER;//3289650
    //center = ((settings->center) * multiply ) >> VOLTAGE_SHIFTER;//3289650
    min = (settings->minDC * multiply ) >> VOLTAGE_SHIFTER;//3289650
    p2pCH2 = (settings->peakpeakDC * multiply ) >> VOLTAGE_SHIFTER;//3289650
    
      //Check if signal in good range 
      if((max >= 391) || (min < 60) || (p2pCH2 > minvpplevel)) 
      {
        //When signal in range stop scanning the channel
         //v1.00y7: one range back on an overload (see CH1)
         if (settings->ADoverload) 
            {
            //if(settings->samplevoltperdiv > 0)settings->samplevoltperdiv--;
            if(settings->displayvoltperdiv > 0) settings->displayvoltperdiv--;
            match_volt_per_div_settings(settings);
            }
         flags &= 0x1;
      }
    }
#endif
  }

  //Start the conversion
  //fpga_do_conversion();
  //Wait until conversion done or touch panel active
  //while (fpga_done_conversion() == 0);
  
  //--------------------------- CH1 --------------------------------------------
  
  //Get the data from a sample run
  //fpga_read_sample_data(&scopesettings.channel1, 5);//100
  //fpga_read_sample_data(&scopesettings.channel2, 5);//100
  //v1.00y8: as in the range search, the current rate and 200 kSa/s together
  autosetup_read_two_rates();

   
  //Check if channel enabled
  if(scopesettings.channel1.enable)
  {
    settings = &scopesettings.channel1;
      
    //Check if on fore last sensitivity still not done
    if(flags & 0x01)
    {
      //Switch to last sensitivity if so
      settings->displayvoltperdiv = 6;
      match_volt_per_div_settings(&scopesettings.channel1);
    }
    
   //If DC mode calculate to offset
   if(!settings->coupling)
   {
    
    //center = ((settings->center) * multiply ) >> VOLTAGE_SHIFTER;//3289650
    //center = settings->center;
#if 0     //v1.01f1: +73 mixed codes and pixels (one pixel off), dc_shift_center instead of the range's scale (x2 off on
          //50 mV/div), invert clamps through the uint16 (399 instead of 0, no limit above 399)
    center = settings->centerDC+73;

    //Adjust the center line based on targeted center
    if(center < center1)
    {
      //Calculate a new trace offset
      //settings->traceposition += ((center1 - center)*112)/100;  //120 mensie cislo posuva hore priebeh
      if (settings->invert) settings->traceposition -= ((center1 - center)*settings->dc_shift_center)/100; 
        else settings->traceposition += ((center1 - center)*settings->dc_shift_center)/100;  //120 mensie cislo posuva hore priebeh
      
      //Make sure it is not out of range
      if(settings->traceposition > 399)//385
      {
          settings->traceposition = 399;
      }
    }
    else
    {
      //Calculate the needed offset
      //offset = ((center - center1)*112)/100;    //110
        offset = ((center - center1)*settings->dc_shift_center)/100;    //110
       
      //Check if current setting large enough to subtract the offset
      if(settings->traceposition > offset)
      {
          //Take of the found offset (of inverting ON or OFF)
          if (settings->invert) settings->traceposition += offset; else settings->traceposition -= offset;
      }
      else
      {
          //Limit on zero
          settings->traceposition = 0;
      }
    }
    
    //Write the new offset to the FPGA
    settings->dcoffset = (center1 - (settings->traceposition))*2;
#endif
    //v1.01f1: offset PWM and trace position from the signal middle in codes (autosetup_dc_center)
    autosetup_dc_center(settings, center1);
   }//end dc copuling 
  }//end channel1 enable
  
  //--------------------------------- CH2 --------------------------------------
  //Check if channel enabled
  if(scopesettings.channel2.enable)
  {
    settings = &scopesettings.channel2;
    
    //Check if on fore last sensitivity still not done
    if(flags & 0x02)
    {
      //Switch to last sensitivity if so
      settings->displayvoltperdiv = 6;
      match_volt_per_div_settings(&scopesettings.channel2);
    }
    
    //center = ((settings->center) * multiply ) >> VOLTAGE_SHIFTER;//3289650
    //center = settings->center;
#if 0     //v1.01f1: +73 mixed codes and pixels (one pixel off), dc_shift_center instead of the range's scale (x2 off on
          //50 mV/div), invert clamps through the uint16 (399 instead of 0, no limit above 399)
    center = settings->centerDC+73;

   //If DC mode calculate to offset
   if(!settings->coupling)
   {
    //Adjust the center line based on targeted center
    if(center < center2)
    {
        //Calculate a new trace offset
        //settings->traceposition += ((center2 - center)*112)/100;
        if (settings->invert) settings->traceposition -= ((center2 - center)*settings->dc_shift_center)/100;
            else settings->traceposition += ((center2 - center)*settings->dc_shift_center)/100;
      
        //Make sure it is not out of range
        if(settings->traceposition > 399)//385
        {
            settings->traceposition = 399;
        }
    }
    else
    {
      //Calculate the needed offset
      //offset = ((center - center2)*112)/100;
      offset = ((center - center2)*settings->dc_shift_center)/100;
       
      //Check if current setting large enough to subtract the offset
      if(settings->traceposition > offset)
      {
          //Take of the found offset (of inverting ON or OFF)
          if (settings->invert) settings->traceposition += offset; else settings->traceposition -= offset;
      }
      else
      {
          //Limit on zero
          settings->traceposition = 0;
      }
    }
    
    //Write the new offset to the FPGA
    settings->dcoffset = (center2 - (settings->traceposition))*2;
#endif
   //If DC mode calculate to offset
   if(!settings->coupling)
   {
    //v1.01f1: offset PWM and trace position from the signal middle in codes (autosetup_dc_center)
    autosetup_dc_center(settings, center2);
   }//end dc copuling 
  }//end channel2 enable
  
//--------------------------- End CH1 & CH2 ------------------------------------
  
  //Check on which bottom check level needs to be used
  if((scopesettings.channel1.enable) && (scopesettings.channel2.enable))
  {
      if ((scopesettings.channel1.traceposition + 100 ) < 399) scopesettings.channel1.traceposition += 100;
      if ((scopesettings.channel2.traceposition - 100 ) > 0)   scopesettings.channel2.traceposition -= 100;
      
      //scopesettings.channel1.traceposition = 399-copesettings.channel1.traceposition ;
      //scopesettings.channel1.traceposition = 399-copesettings.channel1.traceposition ;
      
      //while ((scopesettings.channel1.traceposition+p2pCH1)<299) scopesettings.channel1.traceposition++;
      //while ((scopesettings.channel2.traceposition-p2pCH2)>0)   scopesettings.channel2.traceposition--;
      
      
      //if ((scopesettings.channel1.traceposition + p2pCH1 ) < 399) scopesettings.channel1.traceposition += p2pCH1;
      //if ((scopesettings.channel2.traceposition - p2pCH2 ) > 0)   scopesettings.channel2.traceposition -= p2pCH2;
      
      
      //if ((scopesettings.channel1.traceposition + minvpplevel ) < 399) scopesettings.channel1.traceposition += minvpplevel;
      //if ((scopesettings.channel2.traceposition - minvpplevel ) > 0)   scopesettings.channel2.traceposition -= minvpplevel;
  }
  
  //If AC mode set to offset to zero
  //if(scopesettings.channel1.coupling) scopesettings.channel1.dcoffset = 0;  //1-AC
  //if(scopesettings.channel2.coupling) scopesettings.channel2.dcoffset = 0;  //1-AC
  
  //Write the new offset to the FPGA
  fpga_set_channel_offset(&scopesettings.channel1);
  fpga_set_channel_offset(&scopesettings.channel2);
  
  //Display the new channel setting
  scope_channel_settings(&scopesettings.channel1, 0);
  scope_channel_settings(&scopesettings.channel2, 0);
  
  //******************************************************************************************************************
  //------------------------------------------------------------------------------------------------------------------
    //Select the channel to work with
  if(scopesettings.triggerchannel == 0)
  {
    settings = &scopesettings.channel1;
  }
  else
  {
    settings = &scopesettings.channel2;
  }
  
    settings->frequencyvalid = 0;

  //v1.00y7: the swing of the trigger channel at the found range (the record read last above), the reference for the
  //frequency search below: a short record at a fast rate on a slower signal holds mostly noise, and its zero crossing
  //threshold (swing / 10 + 2 codes) is crossed by the noise, so a "frequency" of the noise was taken and the time base
  //set to it. A rate counts only when its record swings at least half of the reference (and 8 codes).
  uint32 refp2p = settings->peakpeakDC;
 
  //----------------------------------------------------------------------------
     
    //for(samplerate=0;samplerate<4;samplerate++)// 6ide do 5ky    //4 do 3
    for(samplerate=0;samplerate<AUTOSETUP_RATES;samplerate++)     //v1.00y8: 6 rates
    {
        /*
        //Show the new settings
        //scope_acqusition_settings(0);
          display_set_fg_color(BLACK_COLOR);
  //Fill the settings background
  display_fill_rect(550, 0, 100, 220);  //x , y , sirka, vyska
  //Display the text with the green color
  //display_set_fg_color(GREEN_COLOR);
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_2);
  display_text(550, 0, "Xtouch");
  display_decimal(550, 10, samplerate);
  
  scopesettings.samplerate = samplerate_for_autosetup[samplerate];
  scopesettings.timeperdiv = sample_rate_time_per_div[samplerate_for_autosetup[samplerate]];
  
            //Show the new settings
  scope_acqusition_settings(0);
        timer0_delay(1000);
        */
  
        //Set the selected sample rate
        fpga_set_sample_rate(samplerate_for_autosetup[samplerate]);

        //Set the matching time base
        fpga_set_time_base(sample_rate_time_per_div[samplerate_for_autosetup[samplerate]]);

        //Start the conversion
        fpga_do_conversion();
        //Wait until conversion done or touch panel active
        while (fpga_done_conversion() == 0);
    
        //Get the data from a sample run
        fpga_read_sample_data(settings, 100);//100
        
        //v1.00y7: not when the record holds less than half of the signal's swing (noise only)
        if(settings->frequencyvalid && ((settings->peakpeakDC < 8) || ((settings->peakpeakDC * 2) < refp2p)))
          settings->frequencyvalid = 0;

        //Check if there is a frequency reading and break the loop if so
        if(settings->frequencyvalid)
        {
        break;
        }
   
    }
  
  //When there is a frequency reading determine the needed time per division setting
  if(settings->frequencyvalid)
  {
    //Can't use the frequency here since it is based on the scopesettings.samplerate variable, which is not used here
    //Calculate the time in nanoseconds for getting three periods on the screen
    //screentime = (float)settings->periodtime * sample_time_converters[samplerate_for_autosetup[samplerate]];
    screentime = (float)((uint64)settings->periodtime << 4) * sample_time_converters[samplerate_for_autosetup[samplerate]];

    //screentime = (float)((uint64)settings->periodtime << 20) * sample_time_converters[samplerate_for_autosetup[samplerate]];


    //Match the found time to the nearest time per division setting
    for(timeperdiv=0;timeperdiv<24;timeperdiv++)
    {
      //When the found time is higher than the selected time per division quit the search
      if(screentime > time_per_div_matching[timeperdiv])
      {
        break;
      }
    }

    //Check if not on the first setting
    if(timeperdiv)
    {
      //If so take one of to get to the right one to use. Also ensures not selecting a non existing setting if none found
      timeperdiv--;
    }

    //Select the found time per division
    scopesettings.timeperdiv = timeperdiv+11;
    //if (scopesettings.samplecount == 15000)scopesettings.samplerate = time_per_div_sample_rate_15k[timeperdiv+11]; 
    //  else 
        scopesettings.samplerate = time_per_div_sample_rate[timeperdiv+11];
  }
  else
  {
    //Set a default sample rate and time per division setting
    scopesettings.timeperdiv = 23;//12
    scopesettings.samplerate = time_per_div_sample_rate[23];//12
  }
  
  //Set the new sample rate in the FPGA
  fpga_set_sample_rate(scopesettings.samplerate);

  //Show the new settings
  scope_acqusition_settings(0);
  
  //Start the conversion
  fpga_do_conversion();
  //Wait until conversion done or touch panel active
  while (fpga_done_conversion() == 0);
    
  //Get the data from a sample run
  fpga_read_sample_data(settings, 100);//100
   
  //------------------------------------------------------------------------------------------------------------------
  //******************************************************************************************************************
  
  //Adjust the trigger level to 50% setting
  scope_do_50_percent_trigger_setup();
  
  //Show it on the display
  scope_trigger_settings(0);
  
  //Also set the FPGA to the AUTO trigger mode
  fpga_set_trigger_mode();

  //v1.00y7: the hardware peak detect as the trace mode wants it again
  fpga_hw_peak_block = 0;
  fpga_set_sample_rate(scopesettings.samplerate);
  fpga_set_trigger_level();
 
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.00w2: Average with a selectable count. average_mode 0 off, 1..AVERAGE_MODES-1 = 2, 4, 8, 16 records.
//Running (exponential) average acc += (new - acc) / N, the accumulator keeps 4 extra bits so small steps are not
//lost. Count 2 behaves like the old (new + old) / 2. The accumulator starts from the current record when the count
//changes (no ramp from an old or undefined value).
static uint8 avg_prev_mode[2] = { 0, 0 };

//v1.00x2: the next averaged display starts again from the current record (ACQ menu Clear)
void scope_average_reset(void)
{
  avg_prev_mode[0] = 0xFF;
  avg_prev_mode[1] = 0xFF;
}

//v1.01d3: the record goes in with its 12 bit rest (acal_frac) and comes out with it: the trace buffer gets the rounded
//code, acal_frac the rest of the accumulator, and the measurements are made from the 12 bit average
void scope_average_channel(uint8 *buffer, uint32 *acc, uint32 channel)
{
  uint32 shift = scopesettings.average_mode;
  uint32 reset = (avg_prev_mode[channel] != scopesettings.average_mode);
  int32  n, a, v;
  uint32 i;
  PCHANNELSETTINGS settings = channel ? &scopesettings.channel2 : &scopesettings.channel1;
  sint8  *fin = acal_frac_for(settings);
  sint8  *fout = (settings->tracebuffer == buffer) ? acal_frac[channel & 1] : 0;

  if(shift > (AVERAGE_MODES - 1))
    shift = AVERAGE_MODES - 1;

  avg_prev_mode[channel] = scopesettings.average_mode;

  for(i = 0; i < MAX_SAMPLE_BUFFER_SIZE; i++)
  {
    n = ((int32)buffer[i] << 4) + (fin ? fin[i] : 0);

    if(reset)
      a = n;
    else
    {
      a = (int32)acc[i];
      a += (n - a) >> shift;
    }

    acc[i]    = (uint32)a;

    v = (a + 8) >> 4;

    if(v > 255)
      v = 255;
    else if(v < 0)
      v = 0;

    buffer[i] = (uint8)v;

    if(fout)
      fout[i] = (sint8)(a - (v << 4));
  }

  //v1.01d3: the 12 bit record and its measurements
  if(fout)
  {
    acal_frac_set_valid(channel & 1, buffer);
    acal_meas_from_buffer(settings, channel & 1);
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00w6: Persistence. The channel traces are drawn into an own full screen layer instead of the screen buffer. The
//layer is put over the cleared trace area with the grid (every non black pixel), so the current traces show in full
//colour and the older ones fade out: after every display the layer is dimmed by the time passed since the previous
//display (1 s: almost gone after 1 s, 3 s: after 3 s; infinite: never dimmed). The layer is cleared when a setting
//changes that moves or rescales the traces, and on request (touch on the selected persistence button).

static uint16 persistbuffer[SCREEN_SIZE];
static uint32 persist_signature = 0;
static uint32 persist_last_ticks = 0;
uint8 persist_clear_request = 1;

#define PERSIST_X       2
#define PERSIST_Y       48
#define PERSIST_WIDTH   728
#define PERSIST_HEIGHT  432

static uint32 scope_persistence_signature(void)
{
  uint32 s = 0;

  s = (s * 31) + scopesettings.timeperdiv;
  s = (s * 31) + scopesettings.samplerate;
  s = (s * 31) + scopesettings.long_mode;
  s = (s * 31) + scopesettings.ACQ_trace;
  s = (s * 31) + scopesettings.thicktrace;
  s = (s * 31) + scopesettings.persistence;
  s = (s * 31) + (uint32)scopesettings.triggerhorizontalposition;
  s = (s * 31) + scopesettings.channel1.enable;
  s = (s * 31) + scopesettings.channel1.displayvoltperdiv;
  s = (s * 31) + scopesettings.channel1.traceposition;
  s = (s * 31) + scopesettings.channel2.enable;
  s = (s * 31) + scopesettings.channel2.displayvoltperdiv;
  s = (s * 31) + scopesettings.channel2.traceposition;

  //Never 0, so the first display after start always clears
  return(s | 1);
}

static void scope_persistence_clear(void)
{
  uint32 y;

  for(y = PERSIST_Y; y < (PERSIST_Y + PERSIST_HEIGHT); y++)
    memset(&persistbuffer[(y * SCREEN_WIDTH) + PERSIST_X], 0, PERSIST_WIDTH * sizeof(uint16));
}

//Returns 1 when persistence is in use. The screen buffer is then the persistence layer until scope_persistence_end
uint32 scope_persistence_begin(void)
{
  uint32 sig;

  if((scopesettings.persistence == 0) || (scopesettings.persistence >= PERSIST_MODES) || scopesettings.waveviewmode)
  {
    persist_clear_request = 1;
    return(0);
  }

  sig = scope_persistence_signature();

  if(persist_clear_request || (sig != persist_signature))
  {
    scope_persistence_clear();
    persist_signature     = sig;
    persist_clear_request = 0;
    persist_last_ticks    = timer0_get_ticks();
  }

  display_set_screen_buffer(persistbuffer);

  return(1);
}

void scope_persistence_end(void)
{
  uint32 x, y, f, dt, tau, now, r, g, b;
  uint16 p, *src, *dst;

  //Layer over the trace area of the screen buffer
  for(y = PERSIST_Y; y < (PERSIST_Y + PERSIST_HEIGHT); y++)
  {
    src = &persistbuffer[(y * SCREEN_WIDTH) + PERSIST_X];
    dst = &displaybuffertmp[(y * SCREEN_WIDTH) + PERSIST_X];

    for(x = 0; x < PERSIST_WIDTH; x++)
    {
      if(src[x])
        dst[x] = src[x];
    }
  }

  display_set_screen_buffer(displaybuffertmp);

  if(scopesettings.persistence == PERSIST_INFINITE)
    return;

  //Dimming by the time passed (ms): factor tau / (tau + dt) in Q8, tau a third of the persistence time
  now = timer0_get_ticks();
  dt  = now - persist_last_ticks;
  persist_last_ticks = now;

  tau = (scopesettings.persistence == 1) ? 333 : 1000;
  f   = (256 * tau) / (tau + dt);

  if(f >= 256)
    return;

  for(y = PERSIST_Y; y < (PERSIST_Y + PERSIST_HEIGHT); y++)
  {
    src = &persistbuffer[(y * SCREEN_WIDTH) + PERSIST_X];

    for(x = 0; x < PERSIST_WIDTH; x++)
    {
      p = src[x];

      if(p)
      {
        r = (((p >> 11) & 0x1F) * f) >> 8;
        g = (((p >> 5) & 0x3F) * f) >> 8;
        b = ((p & 0x1F) * f) >> 8;

        src[x] = (uint16)((r << 11) | (g << 5) | b);
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.01k1: the X-Y window of 'width' samples, 'before' of them before the trigger, kept inside the record (0 ..
//totalsamples - 1): the trigger near the start went below 0 (uint32: far out of the buffer), near the end past the record
static void scope_xy_window(int32 before, int32 width, uint32 *first, uint32 *last)
{
  int32 total = (int32)fpgasettings.totalsamples;
  int32 s = (int32)disp_trigger_index - before;

  if((total <= 0) || (total > MAX_SAMPLE_BUFFER_SIZE))
    total = MAX_SAMPLE_BUFFER_SIZE;

  if(width > total)
    width = total;

  if(s > (total - width))
    s = total - width;

  if(s < 0)
    s = 0;

  *first = (uint32)s;
  *last  = (uint32)(s + width);
}

void scope_display_trace_data(void)
{
  PTHUMBNAILDATA thumbnaildata; 

  //v1.00q6: the spectrum analyser view replaces the trace display (not in waveform view mode)
  if(spectrum_is_active() && !scopesettings.waveviewmode)
  {
    spectrum_display();
    return;
  }

  //v1.00t1: so does the frequency response view
  if(bode_is_active() && !scopesettings.waveviewmode)
  {
    bode_display();
    return;
  }

  //v1.00z0: a saved roll record of the logger roll: 1 column per pixel, the part shown when it was saved
  if(scopesettings.waveviewmode && scopesettings.long_mode && rollview_count)
  {
    scope_roll_view_draw();
    return;
  }

  //thumbnaildata = &viewthumbnaildata[0]; 
  thumbnaildata = &viewthumbnaildata[viewcurrentindex];
  
  //See if it is possible to rework this to fixed point. A 32 bit mantissa is not accurate enough though

  //On the scope the last pixel interleaving is not working properly. Don't know why.

  //Check out the sin x/x interpolation downloaded from keysight (Sine wave reproduction using Sinc interpolation - v.1.0.py)

  //This needs more code to skip when stopped and no changes are made. It seems to be ok without this, but what is not needed is not needed
  //In the display trace routine the display only needs to be redrawn when certain conditions apply
  //  The user changes the sample rate or the time per div setting. Might need to block the setting of the sample rate when stopped because that makes no change to the current sample buffer.
  //  The user moves pointers around. Trace up and down should work, and trigger left and right. Changing the trigger level should not do anything, or even be disabled

  //Need to compensate for the position being on the left side of the pointer
  //uint32 triggerposition = scopesettings.triggerhorizontalposition+4; //+7
  int32 triggerposition = scopesettings.triggerhorizontalposition; //+7
  //int32 triggerposition = scopesettings.triggerhorizontalposition;//*disp_xpos_per_sample; //+7

  //Check if a trigger position has been found
  if(disp_have_trigger == 0)
  {
    //When not use the center of the sample buffer
    
    //disp_trigger_index = (scopesettings.samplecount / 2); 
    //disp_trigger_index = (1500); // 
    disp_trigger_index = (fpgasettings.settriggerpoint); 
    //disp_trigger_index = scopesettings.FPGA_trigger_point;
  } 

  //if (dev_mode) disp_trigger_index = (fpgasettings.settriggerpoint); 
  
  //Make sure the two settings are in range of the tables!!!!
  //SKipp displaying if not????

  //The amount of x positions needed per sample is based on the number of pixels per division, the set time per division and the sample rate.
 // if(scopesettings.long_mode) disp_xpos_per_sample = (5.0*frequency_per_div[scopesettings.timeperdiv]) / sample_rate[scopesettings.samplerate];
  //  else disp_xpos_per_sample = (50.0 * frequency_per_div[scopesettings.timeperdiv]) / sample_rate[scopesettings.samplerate];
 /* 
 //--------
// 1. Výpočet zoomu (bezo zmeny)
if(scopesettings.long_mode) {
    disp_xpos_per_sample = (5.0 * (double)frequency_per_div[scopesettings.timeperdiv]) / (double)sample_rate[scopesettings.samplerate];
} else {
    disp_xpos_per_sample = (50.0 * (double)frequency_per_div[scopesettings.timeperdiv]) / (double)sample_rate[scopesettings.samplerate];
}*/
  
    if(scopesettings.long_mode) disp_xpos_per_sample = (5.0*frequency_per_div[scopesettings.timeperdiv]) / sample_rate[scopesettings.samplerate];
    else disp_xpos_per_sample = (50.0 * frequency_per_div[scopesettings.timeperdiv]) / sample_rate[scopesettings.samplerate];

  //This gives the step size for going through the samples. Is also the linear interleaving step for the y direction
  disp_sample_step = 1.0 / disp_xpos_per_sample;

  //The displayable x range is based on the number of samples and the number of x positions needed per sample
  //Halved to allow trigger position to be in the center
  //double xrange = (scopesettings.samplecount * disp_xpos_per_sample);// / 2.0;
  double xrange = (fpgasettings.totalsamples * disp_xpos_per_sample);// / 2.0;

  //x range needs to be at least 1 pixel
  if(xrange < 1.0)
  {
    xrange = 1.0;
  }
  else if(xrange > fpgasettings.totalsamples)
   // else if(xrange > 725.0)
  {
    //Limit on max screen pixels to avoid disp_xend becoming 0x80000000 due to overflow
    xrange = fpgasettings.totalsamples;// - fpgasettings.settriggerpoint;//725.0;//comment
  }

  //Calculate the start and end x coordinates
  disp_xstart = triggerposition - xrange;
  disp_xend = triggerposition + xrange;
  
  //Limit on actual start of trace display
  if(disp_xstart < 3)
  {
    disp_xstart = 3;
  }

  //And limit on the actual end of the trace display
  if(disp_xend > 727)//725
  {
    disp_xend = 727;
  }
  
  //And limit for long view the trace display
  if(disp_xend < 1)
  {
    disp_xend = 1;
  }
/*
    disp_first_sample = disp_trigger_index - (((725.0 / disp_xpos_per_sample) * triggerposition) / 725.0) - 1;
  //disp_first_sample = disp_trigger_index - (int32)((float)triggerposition / disp_xpos_per_sample) - 1;

  //disp_first_sample = disp_trigger_index - (((727.0 / disp_xpos_per_sample) * triggerposition) / 727.0) - 1;

  //If below the first sample limit it on the first sample
  if(disp_first_sample < 0)
  {
    disp_first_sample = 0;
  }
  */
  // Conversion of pixels to number of samples (offset from trigger point)
  float samples_offset = (float)scopesettings.triggerhorizontalposition / disp_xpos_per_sample;

  // Determining the first sample for the start of the display
  //disp_first_sample = fpgasettings.settriggerpoint - (int32)samples_offset;
  
  //v1.00s2: signed arithmetic. disp_trigger_index is uint32, so "disp_trigger_index - disp_first_sample" wrapped to a
  //huge number as soon as the window was scrolled past the trigger point (trigger off the screen to the left). The
  //position became garbage and the next display put the window back at the start of the record (the jump to the start).
  //disp_first_sample = disp_trigger_index - (int32)samples_offset;
  disp_first_sample = (int32)disp_trigger_index - (int32)samples_offset;

  // Safety fuses (rounding treatment)
  if (disp_first_sample < 0) disp_first_sample = 0;

  // Checking to make sure we don't "overflow" past the end of the buffer (totalsamples)
  int32 screen_width_samples = (int32)(725.0 / disp_xpos_per_sample);
  //if ((disp_first_sample + screen_width_samples) > fpgasettings.totalsamples) 
  //{
  //  disp_first_sample = fpgasettings.totalsamples - screen_width_samples;
  //}
  //v1.00s2: never below 0, also when the screen holds more samples than the record
  {
    int32 max_first = (int32)fpgasettings.totalsamples - screen_width_samples;

    if(max_first < 0)
      max_first = 0;

    if(disp_first_sample > max_first)
      disp_first_sample = max_first;
  }
 
  // If the fuses changed disp_first_sample, we also adjust the position of the arrow on the display
  //scopesettings.triggerhorizontalposition = (int32)((fpgasettings.settriggerpoint - disp_first_sample) * disp_xpos_per_sample);
  //scopesettings.triggerhorizontalposition = (int32)((disp_trigger_index - disp_first_sample) * disp_xpos_per_sample);
  scopesettings.triggerhorizontalposition = (int32)(((int32)disp_trigger_index - disp_first_sample) * disp_xpos_per_sample);

  //v1.01h9: the screen x of the trigger crossing: the trace draws sample i at disp_xstart + (i - disp_first_sample) *
  //disp_xpos_per_sample (disp_xstart is 3 here, so the old pointer at triggerhorizontalposition was 3 px left of it)
  disp_trigger_x = disp_xstart + (int32)((((double)disp_trigger_index + disp_trigger_frac - (double)disp_first_sample) * disp_xpos_per_sample) + 0.5);

  //v1.00w1: record shorter than the screen. The code above always put the record start on the left edge (first
  //sample clamped to 0 overrode the position) and disp_xstart / disp_xend were the whole record length on both sides
  //of the trigger, so samples past the end of the record (old buffer data) were drawn too. Now the record is drawn
  //exactly from its first to its last sample, at the set position, kept completely on the screen.
  if(((double)fpgasettings.totalsamples * disp_xpos_per_sample) <= 724.0)
  {
    int32 reclen = (int32)(((double)fpgasettings.totalsamples - 1.0) * disp_xpos_per_sample);
    int32 x0     = triggerposition - (int32)((double)disp_trigger_index * disp_xpos_per_sample);

    if(x0 > (727 - reclen))
      x0 = 727 - reclen;

    if(x0 < 3)
      x0 = 3;

    disp_first_sample = 0;
    disp_xstart       = x0;
    disp_xend         = x0 + reclen;

    if(disp_xend > 727)
      disp_xend = 727;

    scopesettings.triggerhorizontalposition = x0 + (int32)((double)disp_trigger_index * disp_xpos_per_sample);

    //v1.01h9: the screen x of the trigger crossing (the record starts at x0 here)
    disp_trigger_x = x0 + (int32)((((double)disp_trigger_index + disp_trigger_frac) * disp_xpos_per_sample) + 0.5);
  }

//-------------------
  
  //This makes sure no reading outside the buffer can occur
  if(disp_sample_step > ((fpgasettings.totalsamples) / 2))
  {
    disp_sample_step = (fpgasettings.totalsamples) / 2;
  }
  //scopesettings.totalsamples

  //If samplestep > 1 might be an idea to draw the in between samples on the same x position to avoid aliasing
  //If sample step < 1 then skip drawing on x positions. The draw line function does the linear interpolation

  //Use a separate buffer to clear the screen
  display_set_screen_buffer(displaybuffertmp);//1

  //Clear the trace portion of the screen
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(2, 48, 728, 432);
  //display_fill_rect(2, 44, 728, 434);       //opravit rozmery

  //Check if not in waveform view mode (Scope mode) with grid disabled
  if((!scopesettings.waveviewmode) || (scopesettings.gridenable))
  {
    //Draw the grid lines and dots based on the grid brightness setting
    scope_draw_grid();
  }

  //Check if scope is in normal display mode
  if(scopesettings.xymodedisplay == 0)
  {
    //The calculations done above need to go here??

    //v1.00w6: with persistence the channel traces go to the persistence layer first
    uint32 persist_on = scope_persistence_begin();

    //Check if channel1 is enabled
    if(scopesettings.channel1.enable)
    {
        //Average mode active only auto and normal mode, no waveview mode
        if((scopesettings.average_mode)&&(!scopesettings.waveviewmode)&&((scopesettings.triggermode==0)||(scopesettings.triggermode==2)))
        {
            //v1.00w2: selectable count (2/4/8/16), old fixed (new + old) / 2 kept below
            scope_average_channel(scopesettings.channel1.tracebuffer, channel1tracebufferAVG, 0);
#if 0
            for (size_t i = 0; i < MAX_SAMPLE_BUFFER_SIZE; i++)
            {
                //scopesettings.channel1.tracebuffer[i]=0;
                scopesettings.channel1.tracebuffer[i] = ((scopesettings.channel1.tracebuffer[i]) + (channel1tracebufferAVG[i]))/2;
                channel1tracebufferAVG[i]=scopesettings.channel1.tracebuffer[i];
            }
#endif
        }
        else
          avg_prev_mode[0] = 0;   //v1.00w2: the next averaging starts fresh
      //Set the trace color for the current channel if overload change to red
      if (scopesettings.channel1.ADoverload)display_set_fg_color(RED_COLOR); 
        else display_set_fg_color(CHANNEL1_COLOR);
        
      switch(scopesettings.ACQ_trace)
      { 
                //Linear trace mode
        case 0: scope_display_channel_linear_trace_old(&scopesettings.channel1); break; // // scope_display_channel_sinx_trace, scope_display_channel_linear_trace
                //Dots trace mode
        case 1: scope_display_channel_dots_trace(&scopesettings.channel1); break;
                //Peak x trace mode
        case 2: scope_display_channel_peak_trace(&scopesettings.channel1); break;
                //Pro x trace mode
        case 3: scope_display_channel_pro_trace(&scopesettings.channel1); break;     
                //v1.00v8: Auto (Linear or Peak by the samples per pixel) and Sin(x)/x
        case TRACE_MODE_AUTO: scope_display_channel_auto_trace(&scopesettings.channel1); break;
        case TRACE_MODE_SINX: scope_display_channel_sinc_trace(&scopesettings.channel1); break;
        case TRACE_MODE_HIRES: scope_display_channel_hires_trace(&scopesettings.channel1); break;   //v1.00w3
                //Sine x trace mode
        //case 4: scope_display_channel_peak_trace(&scopesettings.channel1); break;
        
        default: scope_display_channel_linear_trace(&scopesettings.channel1); break;   
      }
                
                      
      //scope_display_channel_sinx_trace(&scopesettings.channel1);
    
      //clear flag overload ADC channel 1      
      if(scopesettings.display_data_done==0) scopesettings.channel1.ADoverload = 0;
        
    }

    //Check if channel2 is enabled
    if(scopesettings.channel2.enable)
    {  
        //Average mode active only auto and normal mode, no waveview mode
        if((scopesettings.average_mode)&&(!scopesettings.waveviewmode)&&((scopesettings.triggermode==0)||(scopesettings.triggermode==2)))
        {
            //v1.00w2: selectable count (2/4/8/16), old fixed (new + old) / 2 kept below
            scope_average_channel(scopesettings.channel2.tracebuffer, channel2tracebufferAVG, 1);
#if 0
            for (size_t i = 0; i < MAX_SAMPLE_BUFFER_SIZE; i++)
            {
                //scopesettings.channel2.tracebuffer[i]=0;

                scopesettings.channel2.tracebuffer[i] = ((scopesettings.channel2.tracebuffer[i]) + (channel2tracebufferAVG[i]))/2;
                channel2tracebufferAVG[i]=scopesettings.channel2.tracebuffer[i];

                //scopesettings.channel2.tracebuffer[i] = scopesettings.channel1.tracebuffer[i];
            }
#endif
        }
        else
          avg_prev_mode[1] = 0;   //v1.00w2: the next averaging starts fresh
        //This can be reduced in parameters by using the channel structure as input and add the color as item in the structure 
        //Go and do the actual trace drawing  
          //Set the trace color for the current channel if overload change to red
        if (scopesettings.channel2.ADoverload)display_set_fg_color(RED_COLOR); 
            else display_set_fg_color(CHANNEL2_COLOR);
        
              switch(scopesettings.ACQ_trace)
      { 
                //Linear trace mode
        case 0: scope_display_channel_linear_trace_old(&scopesettings.channel2); break; // scope_display_channel_linear_trace
                //Dots trace mode
        case 1: scope_display_channel_dots_trace(&scopesettings.channel2); break;
                //Peak x trace mode
        case 2: scope_display_channel_peak_trace(&scopesettings.channel2); break;
                //Pro x trace mode
        case 3: scope_display_channel_pro_trace(&scopesettings.channel2); break;     
                //v1.00v8: Auto (Linear or Peak by the samples per pixel) and Sin(x)/x
        case TRACE_MODE_AUTO: scope_display_channel_auto_trace(&scopesettings.channel2); break;
        case TRACE_MODE_SINX: scope_display_channel_sinc_trace(&scopesettings.channel2); break;
        case TRACE_MODE_HIRES: scope_display_channel_hires_trace(&scopesettings.channel2); break;   //v1.00w3
                //Sine x trace mode
        //case 4: scope_display_channel_peak_trace(&scopesettings.channel1); break;
        
        default: scope_display_channel_linear_trace(&scopesettings.channel2); break;   
      }
              
        //scope_display_channel_linear_trace(&scopesettings.channel2);
    
        //clear flag overload ADC channel 2        
        if(scopesettings.display_data_done==0) scopesettings.channel2.ADoverload = 0;

    }

    //v1.00w6: persistence layer (old traces fading, current trace in full colour) on the screen
    if(persist_on)
      scope_persistence_end();

      //uint32 backup_settings = 0;
  
  //backup_settings = settings;
    //Check and displaying of REFx.
    display_REFx_data();
    
    //Check and displaying of MATHx.
    display_MATHx_data();

    //v1.01a2: the I2C decoder layer
    scope_i2c_display();
    
    //settings = backup_settings;
    //--------------------------------------------------------------------------

    //scope_test_trigerposition_value();
    
    
    //--------------------------------------------------------------------------
    //Displaying of FFT needs to be added here.

  }
  else
  {
    //Scope set to x y display mode
    //Set x-y mode display trace color
    display_set_fg_color(XYMODE_COLOR);

#if 0 //v1.01k1: inside the record
    uint32 index = disp_trigger_index - 315;
    uint32 last = index + 730;
#endif
    uint32 index, last;     //v1.01k1

    scope_xy_window(315, 730, &index, &last);

    //Need two samples per channel
    uint32 x1,x2;
    uint32 y1,y2;

    //Get the samples for the first point
    x1 = scope_get_x_sample(&scopesettings.channel1, index);
    y1 = scope_get_y_sample(&scopesettings.channel2, index);
    
    //Handle all the needed samples
    for(;index<last;index++)
    {
      //Get the samples for the next point
      x2 = scope_get_x_sample(&scopesettings.channel1, index);
      y2 = scope_get_y_sample(&scopesettings.channel2, index);

      //Draw the line between these two points
      display_draw_line(x1, y1, x2, y2);

      //Swap the points for drawing the next part
      x1 = x2;
      y1 = y2;
    }
  }

  //Draw the cursors with their measurement displays
  scope_draw_time_cursors();
  scope_draw_volt_cursors();
  scope_display_cursor_measurements();

  //Draw the signal center, trigger level and trigger position pointers
  scope_draw_pointers();

  //Show the enabled measurements on the screen
  scope_display_measurements();  

  //Check if in waveform view
  if(scopesettings.waveviewmode)
  {
    //Display the file name
    //Use white text and font_0
    display_set_fg_color(WHITE_COLOR);
    display_set_font(&font_0);
 
          
#if 0 //v1.01i1: the name of the file (a tap on it opens the name keyboard)
    if(onoffRTC) //if RTCon view rtc info
      {
      decodethumbnailfilename(thumbnaildata->filename);
      display_text(488, 70, filenameRTC);   //500 48 , 490 58
      } else display_text(555, 70, thumbnaildata->filename); //550 48 //display_text(555, 70, viewfilename); //550 48
#endif
    scope_draw_file_tag(thumbnaildata, viewtype);
    (void)thumbnaildata;
  }
  
  //Copy it to the actual screen buffer
  display_set_source_buffer(displaybuffertmp);//1
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(2, 48, 728, 432);
  //display_copy_rect_to_screen(2, 44, 728, 434);       //opravit rozmery

  //v1.01b8: the decoder trigger found in this record: STOP
  scope_dec_trigger_after();
}

//----------------------------------------------------------------------------------------------------------------------------------

int32 scope_get_x_sample(PCHANNELSETTINGS settings, int32 index)
{
  register int32 sample;

  //Center adjust the sample
  sample = (int32)settings->tracebuffer[index] - 128;

  //Get the sample and adjust the data for the correct voltage per div setting
  sample = (sample * settings->input_calibration[settings->samplevoltperdiv]) >> VOLTAGE_SHIFTER;
  
  //increase sample and adjust the data for the correct value DCshift on DC mode
  //sample += ((settings->dcoffset*100)/settings->dc_shift_size);

  //Scale the sample based on the two volt per div settings when they differ
  if(settings->displayvoltperdiv != settings->samplevoltperdiv)
  {
    //Scaling factor is based on the two volts per division settings
    sample = (sample * vertical_scaling_factors[settings->displayvoltperdiv][settings->samplevoltperdiv]) / 10000;
  }
  
  //Offset the sample on the screen
  //****************************************************************************
#if 0     //v1.01f0: DC offset shift inline, now channel_dc_shift_px (shared with the trigger level)
  if(settings->displayvoltperdiv == 6) sample = settings->traceposition + sample + (((settings->dcoffset*100)/settings->dc_shift_size)*2);
    else sample = settings->traceposition + sample + ((settings->dcoffset*100)/settings->dc_shift_size);
#endif
  sample = settings->traceposition + sample + channel_dc_shift_px(settings);
  //sample = settings->traceposition + sample + (settings->dcoffset*100)/220;
  // ak je softverove nasobenie 50mV 1x, 100mV 1x, dc posun nasobit *2 
  //if(settings->displayvoltperdiv == 6) sample = settings->traceposition + sample + (((settings->dcoffset*100)/settings->dc_shift_size)*2);
    //else sample = settings->traceposition + sample + ((settings->dcoffset*100)/settings->dc_shift_size);
  //if(settings->displayvoltperdiv == 6) sample = (settings->traceposition) + sample*4; else sample = settings->traceposition + sample + ((settings->dcoffset*100)/settings->dc_shift_size);
  //if(settings->displayvoltperdiv == 6) sample = ((settings->traceposition)) + sample;
  //else sample = settings->traceposition + sample;
  //sample = 202+ sample;
  //****************************************************************************

  //Limit sample on min displayable
  if(sample < 0)
  {
    sample = 0;
  }

  //Limit the sample on max displayable
  if(sample > 399)//401 403
  {
    sample = 399;//401 403
  }

  //The x center position has an extra offset compared to the y trace position
  return(sample + 163);//165
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.01d3: the screen position of a sample in 1/16 pixel from the 12 bit record (trace buffer + acal_frac), the same
//steps as scope_get_y_sample. Without the 12 bit rest the 8 bit sample.
int32 scope_get_y_sample16(PCHANNELSETTINGS settings, int32 index)
{
  int32  s16, sample;
  sint8  *f = math_sample ? 0 : acal_frac_for(settings);

  //v1.01h9: Math has its own heights (ref_and_math.c)
  if(math_sample)
    return(math_y_sample16(index));

  if(math_sample)
    s16 = ((int32)scopesettings.math_tracebuffer[index] - 128) << 4;
  else
    s16 = (((int32)settings->tracebuffer[index] - 128) << 4) + (f ? f[index] : 0);

  //Volts per div (input_calibration >> VOLTAGE_SHIFTER), in 1/16 pixel
  sample = (int32)(((int64)s16 * settings->input_calibration[settings->samplevoltperdiv]) >> VOLTAGE_SHIFTER);

  if(settings->displayvoltperdiv != settings->samplevoltperdiv)
    sample = (sample * vertical_scaling_factors[settings->displayvoltperdiv][settings->samplevoltperdiv]) / 10000;

#if 0     //v1.01f0: DC offset shift inline, now channel_dc_shift_px (shared with the trigger level)
  if(settings->displayvoltperdiv == 6)
    sample += (settings->traceposition + (((settings->dcoffset * 100) / settings->dc_shift_size) * 2)) << 4;
  else
    sample += (settings->traceposition + ((settings->dcoffset * 100) / settings->dc_shift_size)) << 4;
#endif
  sample += (settings->traceposition + channel_dc_shift_px(settings)) << 4;

  if(sample < 0)
    sample = 0;

  if(sample > (399 << 4))
    sample = 399 << 4;

  return((448 << 4) - sample);
}

int32 scope_get_y_sample(PCHANNELSETTINGS settings, int32 index)
{
  register int32 sample;
  sint8 *f;

  //v1.01h9: Math has its own heights (ref_and_math.c), not the codes drawn with the settings of CH1
  if(math_sample)
    return(math_y_sample(index));

  //v1.01d3: with the 12 bit rest of the record the position from 1/16 code (the same truncation as below)
  if(!math_sample && ((f = acal_frac_for(settings)) != 0))
  {
    int32 s16 = (((int32)settings->tracebuffer[index] - 128) << 4) + f[index];

    sample = (int32)(((int64)s16 * settings->input_calibration[settings->samplevoltperdiv]) >> (VOLTAGE_SHIFTER + 4));

    if(settings->displayvoltperdiv != settings->samplevoltperdiv)
      sample = (sample * vertical_scaling_factors[settings->displayvoltperdiv][settings->samplevoltperdiv]) / 10000;

#if 0     //v1.01f0: DC offset shift inline, now channel_dc_shift_px (shared with the trigger level)
    if(settings->displayvoltperdiv == 6) sample = settings->traceposition + sample + (((settings->dcoffset*100)/settings->dc_shift_size)*2);
    else sample = settings->traceposition + sample + ((settings->dcoffset*100)/settings->dc_shift_size);
#endif
    sample = settings->traceposition + sample + channel_dc_shift_px(settings);

    if(sample < 0)
      sample = 0;

    if(sample > 399)
      sample = 399;

    return(448 - sample);
  }
  
  if (math_sample) sample = (int32)scopesettings.math_tracebuffer[index] - 128;
  //Center adjust the sample
  else sample = (int32)settings->tracebuffer[index] - 128;


    //Get the sample and adjust the data for the correct voltage per div setting
    sample = (sample * settings->input_calibration[settings->samplevoltperdiv]) >> VOLTAGE_SHIFTER;

    //increase sample and adjust the data for the correct value DCshift on DC mode
    //sample += ((settings->dcoffset*100)/settings->dc_shift_size);

    //Scale the sample based on the two volt per div settings when they differ
    if(settings->displayvoltperdiv != settings->samplevoltperdiv)
    {
      //Scaling factor is based on the two volts per division settings
      sample = (sample * vertical_scaling_factors[settings->displayvoltperdiv][settings->samplevoltperdiv]) / 10000;
    }

    //Offset the sample on the screen
    //****************************************************
    //220 - nastavi poziciu signalu na 0 pri aplikacii offsetu, mensia hodnota posuva signal vyssie
    //sample = settings->traceposition + sample + (settings->dcoffset*100)/220;//220 OK,  204
    //sample = settings->traceposition + sample + ((settings->dcoffset*100)/settings->dc_shift_size);
    //if(settings->displayvoltperdiv == 6) sample = settings->traceposition + sample + (((settings->dcoffset*100)/settings->dc_shift_size)*2);
      //else sample = settings->traceposition + sample + ((settings->dcoffset*100)/settings->dc_shift_size);
#if 0     //v1.01f0: DC offset shift inline, now channel_dc_shift_px (shared with the trigger level)
    if(settings->displayvoltperdiv == 6) sample = settings->traceposition + sample + (((settings->dcoffset*100)/settings->dc_shift_size)*2);
    //if(settings->displayvoltperdiv == 6) sample = ((settings->traceposition)) + sample + ((settings->dcoffset*100)/settings->dc_shift_size); //else sample = settings->traceposition + sample + ((settings->dcoffset*100)/settings->dc_shift_size);
    else sample = settings->traceposition + sample + ((settings->dcoffset*100)/settings->dc_shift_size);
#endif
    sample = settings->traceposition + sample + channel_dc_shift_px(settings);
    //else sample = settings->traceposition + sample;
    //****************************************************************************

    //Limit sample on min displayable
    if(sample < 0)
    {
      sample = 0;
    }

    //Limit the sample on max displayable
    if(sample > 399)//401  403 ok
    {
      sample = 399;//401
    }

  //Display y coordinates are inverted to signal orientation
  return(448 - sample);//448
}

//----------------------------------------------------------------------------------------------------------------------------------


//==============================================================================

void scope_display_channel_linear_trace(PCHANNELSETTINGS settings)  //povodna 2
{
    double inputindex = disp_first_sample;
    register int32 lastx = disp_xstart;
    register int32 xpos = disp_xstart + 1;

    register PDISPLAYPOINTS tracepoints = settings->tracepoints;

    // Získaj prvú vzorku
    int32 sample1 = scope_get_y_sample(settings, disp_first_sample);

    // Ulož prvý bod do bufferu
    tracepoints->x = lastx;
    tracepoints->y = sample1;
    tracepoints++;
    settings->noftracepoints = 1;

    // Pre každý pixel na obrazovke
    for (; xpos < disp_xend; xpos++)
    {
        int32 sample_max = INT32_MIN;
        int32 sample_min = INT32_MAX;

        // Určíme rozsah vzoriek, ktoré spadajú do tohto pixelu
        double end_index = inputindex + disp_sample_step;
        int start_idx = (int)inputindex;
        int end_idx_int = (int)end_index;

        if (end_idx_int == start_idx) end_idx_int++; // aspoň jedna vzorka

        // Peak-detector: prebehni všetky vzorky a nájdi min/max
        for (int i = start_idx; i < end_idx_int; i++)
        {
            int32 s = scope_get_y_sample(settings, i);
            if (s > sample_max) sample_max = s;
            if (s < sample_min) sample_min = s;
        }

        // Voliteľne: môžeš použiť priemer, alebo min/max pre zachovanie špičiek
        //int32 y_to_draw = (sample_max + sample_min) / 2;
        int32 y_to_draw = sample_min;

        // Ulož bod do bufferu
        tracepoints->x = xpos;
        tracepoints->y = y_to_draw;
        tracepoints++;
        settings->noftracepoints++;

        // Nakresli čiaru medzi predchádzajúcim a aktuálnym bodom
        display_draw_line(lastx, sample1, xpos, y_to_draw);

        // Priprav sa na ďalší pixel
        sample1 = y_to_draw;
        lastx = xpos;
        inputindex += disp_sample_step;
    }
}
//==============================================================================
void scope_display_channel_linear_trace3(PCHANNELSETTINGS settings)
{
    double inputindex = disp_first_sample;
    register int32 xpos = disp_xstart;

    // Tracepoints buffer (nepoužívame na spojnice, ale nech ostane konzistentný)
    register PDISPLAYPOINTS tracepoints = settings->tracepoints;
    settings->noftracepoints = 0;

    // Pre každý pixel na obrazovke
    for (; xpos < disp_xend; xpos++)
    {
        int32 sample_max = INT32_MIN;
        int32 sample_min = INT32_MAX;

        // Rozsah vzoriek patriacich tomuto pixelu
        double end_index = inputindex + disp_sample_step;
        int start_idx = (int)inputindex;
        int end_idx_int = (int)end_index;

        // Vždy aspoň jedna vzorka
        if (end_idx_int <= start_idx)
            end_idx_int = start_idx + 1;

        // Peak-detector
        for (int i = start_idx; i < end_idx_int; i++)
        {
            int32 s = scope_get_y_sample(settings, i);

            if (s > sample_max) sample_max = s;
            if (s < sample_min) sample_min = s;
        }

        // Bezpečnostná poistka
        if (sample_min == INT32_MAX || sample_max == INT32_MIN)
            continue;

        // VYKRESLENIE PEAKU – JEDEN PIXEL = VERTIKÁLNA ČIARA
        display_draw_line(xpos, sample_min, xpos, sample_max);

        // Voliteľné: uložíme stred do tracepoints (napr. pre kurzory)
        tracepoints->x = xpos;
        tracepoints->y = (sample_min + sample_max) >> 1;
        tracepoints++;
        settings->noftracepoints++;

        inputindex += disp_sample_step;
    }
}

//==============================
//----------------------------------------------------------------------------------------------------------------------------------

//v1.00w5: trace drawing with the selectable width. With the thick trace on, a line is drawn a second time one pixel
//lower (flat lines) or one pixel to the right (steep lines), a dot becomes 2 x 2 pixels. Kept on the trace area.
#define TRACE_X_MAX   727
#define TRACE_Y_MAX   448

void scope_trace_line(int32 x1, int32 y1, int32 x2, int32 y2)
{
  int32 dx, dy;

  display_draw_line(x1, y1, x2, y2);

  if(!scopesettings.thicktrace)
    return;

  dx = (x2 > x1) ? (x2 - x1) : (x1 - x2);
  dy = (y2 > y1) ? (y2 - y1) : (y1 - y2);

  if(dx >= dy)
  {
    y1 = (y1 < TRACE_Y_MAX) ? (y1 + 1) : y1;
    y2 = (y2 < TRACE_Y_MAX) ? (y2 + 1) : y2;
  }
  else
  {
    x1 = (x1 < TRACE_X_MAX) ? (x1 + 1) : x1;
    x2 = (x2 < TRACE_X_MAX) ? (x2 + 1) : x2;
  }

  display_draw_line(x1, y1, x2, y2);
}

void scope_trace_pixel(int32 x, int32 y)
{
  display_draw_pixel(x, y);

  if(!scopesettings.thicktrace)
    return;

  if(x < TRACE_X_MAX)
    display_draw_pixel(x + 1, y);

  if(y < TRACE_Y_MAX)
  {
    display_draw_pixel(x, y + 1);

    if(x < TRACE_X_MAX)
      display_draw_pixel(x + 1, y + 1);
  }
}

void scope_display_channel_linear_trace_old(PCHANNELSETTINGS settings)  //povodny s preskakovanim vzoriek
{
  double inputindex;

  register int32 previousindex;
  register int32 currentindex;
  register int32 sample1 = 0;
  register int32 sample2 = 0;
  register uint32 lastx = disp_xstart;
  register uint32 xpos = disp_xstart + 1;

  register PDISPLAYPOINTS tracepoints = settings->tracepoints;

  //Get the processed sample
  sample1 = scope_get_y_sample(settings, disp_first_sample);

  //Store the first sample in the trace points buffer
  tracepoints->x = lastx;
  tracepoints->y = sample1;
  tracepoints++;

  //Start with one tracepoint
  settings->noftracepoints = 1;

  //Step to the next input index
  inputindex = disp_first_sample + disp_sample_step;

  //The previous index is the index of the first sample
  previousindex = disp_first_sample;

  //Process the sample data to screen data
  for(; xpos < disp_xend; inputindex += disp_sample_step, xpos++)
  {
    //Get the current integer index into the sample buffer
    currentindex = inputindex;

    //Check if linear approximation needs to be done. (Only when step < 1) pixels are skipped if so.
    if(currentindex != previousindex)
    {
      //Set new previous index
      previousindex = currentindex;

      //Get the processed sample
      sample2 = scope_get_y_sample(settings, currentindex);

      //Store the second sample in the screen buffer
      tracepoints->x = xpos;
      tracepoints->y = sample2;
      tracepoints++;

      //One more tracepoint
      settings->noftracepoints++;
      
      //Need to draw a line here
      scope_trace_line(lastx, sample1, xpos, sample2);
    //display_draw_pixel(lastx, sample1);
    //display_draw_pixel(xpos, sample2);

      sample1 = sample2;

      lastx = xpos;
    }
  }

  //When step less then 1 the last pixel needs to be interpolated between current sample and next sample.
  if(disp_sample_step < 1.0)
  {
    //Calculate the scaler for the last y value based on the x distance from the last drawn position to the end of the screen
    //divided by the x distance it takes to where the next position should be drawn (Number of x steps per sample)
    //v1.00w0: the old tail read the sample at the end position, which is the same sample as the last drawn one
    //(index truncated), and divided by the scaler instead of multiplying, so the last part of the trace was flat.
    //Now: interpolate towards the next sample by the fraction of the sample distance that fits up to the end.
    //double scaler =  (727.0 - lastx) / disp_xpos_per_sample;    // (1 / samplestep);    //725
    //sample2 = scope_get_y_sample(settings, inputindex);
    //sample2 = sample1 + ((double)((double)sample2 - (double)sample1) / scaler);
    double scaler = (double)(xpos - lastx) * disp_sample_step;
    int32  nextindex = previousindex + 1;

    if(nextindex > ((int32)fpgasettings.totalsamples - 1))
      nextindex = (int32)fpgasettings.totalsamples - 1;

    if(scaler > 1.0)
      scaler = 1.0;

    //Get the processed sample
    sample2 = scope_get_y_sample(settings, nextindex);

    sample2 = sample1 + (int32)(((double)sample2 - (double)sample1) * scaler);

    //Store the last sample in the screen buffer
    tracepoints->x = xpos;
    tracepoints->y = sample2;
    tracepoints++;

    //One more tracepoint
    settings->noftracepoints++;

    //Draw the last line
    if(xpos != lastx)
      scope_trace_line(lastx, sample1, xpos, sample2);
    //display_draw_pixel(lastx, sample1);
    //display_draw_pixel(xpos, sample2);
  }
}
 
//==============================================================================
void scope_display_channel_dots_trace(PCHANNELSETTINGS settings)//1
{
  double inputindex;

  register int32 previousindex;
  register int32 currentindex;
  register int32 sample1 = 0;
  register int32 sample2 = 0;
  register uint32 lastx = disp_xstart;
  register uint32 xpos = disp_xstart + 1;

  register PDISPLAYPOINTS tracepoints = settings->tracepoints;

  //Get the processed sample
  sample1 = scope_get_y_sample(settings, disp_first_sample);

  //Store the first sample in the trace points buffer
  tracepoints->x = lastx;
  tracepoints->y = sample1;
  tracepoints++;

  //Start with one tracepoint
  settings->noftracepoints = 1;

  //Step to the next input index
  inputindex = disp_first_sample + disp_sample_step;

  //The previous index is the index of the first sample
  previousindex = disp_first_sample;

  //Process the sample data to screen data
  for(; xpos < disp_xend; inputindex += disp_sample_step, xpos++)
  {
    //Get the current integer index into the sample buffer
    currentindex = inputindex;

    //Check if linear approximation needs to be done. (Only when step < 1) pixels are skipped if so.
    if(currentindex != previousindex)
    {
      //Set new previous index
      previousindex = currentindex;

      //Get the processed sample
      sample2 = scope_get_y_sample(settings, currentindex);

      //Store the second sample in the screen buffer
      tracepoints->x = xpos;
      tracepoints->y = sample2;
      tracepoints++;

      //One more tracepoint
      settings->noftracepoints++;
      
      //Need to draw a dots here
      scope_trace_pixel(lastx, sample1);
      scope_trace_pixel(xpos, sample2);

      sample1 = sample2;

      lastx = xpos;
    }
  }

  //When step less then 1 the last pixel needs to be interpolated between current sample and next sample.
  if(disp_sample_step < 1.0)
  {
    //Calculate the scaler for the last y value based on the x distance from the last drawn position to the end of the screen
    //divided by the x distance it takes to where the next position should be drawn (Number of x steps per sample)
    //v1.00w0: same tail fix as Linear (next sample, multiply by the fraction). The interpolated end point is only
    //stored for the thumbnail, it is not a sample so no dot is drawn for it.
    //double scaler =  (727.0 - lastx) / disp_xpos_per_sample;    // (1 / samplestep);    //725
    //sample2 = scope_get_y_sample(settings, inputindex);
    //sample2 = sample1 + ((double)((double)sample2 - (double)sample1) / scaler);
    double scaler = (double)(xpos - lastx) * disp_sample_step;
    int32  nextindex = previousindex + 1;

    if(nextindex > ((int32)fpgasettings.totalsamples - 1))
      nextindex = (int32)fpgasettings.totalsamples - 1;

    if(scaler > 1.0)
      scaler = 1.0;

    //Get the processed sample
    sample2 = scope_get_y_sample(settings, nextindex);

    sample2 = sample1 + (int32)(((double)sample2 - (double)sample1) * scaler);

    //Store the last sample in the screen buffer
    tracepoints->x = xpos;
    tracepoints->y = sample2;
    tracepoints++;

    //One more tracepoint
    settings->noftracepoints++;

    //Draw the last dot
    scope_trace_pixel(lastx, sample1);
    //display_draw_pixel(xpos, sample2);
  }
}
//==============================================================================
//v1.00w0: old Peak kept for reference. It did not join neighbouring pixels (gaps on steep edges) and with less than
//one sample per pixel it drew the same sample as a dot on every pixel (only horizontal dashes on the screen).
#if 0
void scope_display_channel_peak_trace(PCHANNELSETTINGS settings)//2
{
    double inputindex = disp_first_sample;
    register int32 xpos = disp_xstart;

    register PDISPLAYPOINTS tracepoints = settings->tracepoints;

    settings->noftracepoints = 0;

    // Pre každý pixel na obrazovke
    for (; xpos < disp_xend; xpos++)
    {
        int32 sample_max = INT32_MIN;
        int32 sample_min = INT32_MAX;

        // Určíme rozsah vzoriek, ktoré spadajú do tohto pixelu
        double end_index = inputindex + disp_sample_step;
        int start_idx = (int)inputindex;
        int end_idx_int = (int)end_index;

        if (end_idx_int == start_idx) end_idx_int++; // aspoň jedna vzorka

        // Prebehni všetky vzorky a nájdi min/max
        for (int i = start_idx; i < end_idx_int; i++)
        {
            int32 s = scope_get_y_sample(settings, i);
            if (s > sample_max) sample_max = s;
            if (s < sample_min) sample_min = s;
        }

        // Ulož min a max do tracepoints (pre prípad ďalšieho spracovania)
        tracepoints->x = xpos;
        tracepoints->y = sample_max;
        tracepoints++;
        tracepoints->x = xpos;
        tracepoints->y = sample_min;
        tracepoints++;
        settings->noftracepoints += 2;

        // Vykresli vertikálny segment medzi min a max
        scope_trace_line(xpos, sample_min, xpos, sample_max);

        // Posuň index vzoriek
        inputindex += disp_sample_step;
    }
}
#endif

//v1.00w0: Peak trace. More than one sample per pixel: every pixel is a vertical line from the minimum to the maximum
//of its samples, and the last sample of the previous pixel is counted in too, so neighbouring pixels are always
//joined and no spike is lost. One sample per pixel or less: there is nothing to detect, the trace is Linear.
void scope_display_channel_peak_trace(PCHANNELSETTINGS settings)//2
{
  double inputindex = disp_first_sample;
  register int32 xpos = disp_xstart;
  register PDISPLAYPOINTS tracepoints = settings->tracepoints;
  int32 last = (int32)fpgasettings.totalsamples - 1;
  int32 start_idx, end_idx, i, s, sample_min, sample_max;

  if(disp_sample_step <= 1.0)
  {
    scope_display_channel_linear_trace_old(settings);
    return;
  }

  settings->noftracepoints = 0;

  for(; xpos < disp_xend; xpos++, inputindex += disp_sample_step)
  {
    //Samples of this pixel
    start_idx = (int32)inputindex;
    end_idx   = (int32)(inputindex + disp_sample_step);

    if(end_idx <= start_idx)
      end_idx = start_idx + 1;

    if(start_idx > last)
      break;

    if(end_idx > (last + 1))
      end_idx = last + 1;

    //Join with the previous pixel: its last sample is part of this column
    if(xpos != disp_xstart)
      start_idx--;

    sample_max = INT32_MIN;
    sample_min = INT32_MAX;

    for(i = start_idx; i < end_idx; i++)
    {
      s = scope_get_y_sample(settings, i);

      if(s > sample_max) sample_max = s;
      if(s < sample_min) sample_min = s;
    }

    //Min and max in the trace points (thumbnail)
    if(settings->noftracepoints <= (TRACE_POINTS_MAX - 2))
    {
      tracepoints->x = xpos;
      tracepoints->y = sample_max;
      tracepoints++;
      tracepoints->x = xpos;
      tracepoints->y = sample_min;
      tracepoints++;
      settings->noftracepoints += 2;
    }

    scope_trace_line(xpos, sample_min, xpos, sample_max);
  }
}
//==============================================================================
//v1.00v8: the drawing mode Auto / Sin x use at the current time base and sample rate (the selected mode otherwise):
//Peak with more than one sample per pixel, Linear (Auto) or Sin x (Sin x) with fewer
uint32 scope_trace_mode_in_use(void)
{
  //v1.00z5: the logger roll has its own rule (a column holds many samples)
  if(scope_roll_ui())
    return(scope_roll_trace_mode());

  uint32 sr = scopesettings.runstate ? time_per_div_sample_rate[scopesettings.timeperdiv] : scopesettings.samplerate;
  double xpps;

  if((scopesettings.ACQ_trace != TRACE_MODE_AUTO) && (scopesettings.ACQ_trace != TRACE_MODE_SINX))
    return(scopesettings.ACQ_trace);

  xpps = ((scopesettings.long_mode ? 5.0 : 50.0) * (double)frequency_per_div[scopesettings.timeperdiv]) / (double)sample_rate[sr];

  //Samples per pixel above one
  if(xpps < 1.0)
    return(2);

  return((scopesettings.ACQ_trace == TRACE_MODE_SINX) ? TRACE_MODE_SINX : 0);
}

//v1.00w3: Hi-Res trace. More than one sample per pixel: every pixel shows the mean of its samples, joined with lines
//to the neighbours. Averaging inside the pixel lowers the noise (like the Hi-Res acquisition of bigger scopes) but
//short spikes get smaller (Peak keeps them). One sample per pixel or less: nothing to average, the trace is Linear.
void scope_display_channel_hires_trace(PCHANNELSETTINGS settings)
{
  double inputindex = disp_first_sample;
  register int32 xpos = disp_xstart;
  register PDISPLAYPOINTS tracepoints = settings->tracepoints;
  int32 last = (int32)fpgasettings.totalsamples - 1;
  int32 start_idx, end_idx, i, sum, cnt, y, lasty = 0;

  if(disp_sample_step <= 1.0)
  {
    scope_display_channel_linear_trace_old(settings);
    return;
  }

  settings->noftracepoints = 0;

  for(; xpos < disp_xend; xpos++, inputindex += disp_sample_step)
  {
    start_idx = (int32)inputindex;
    end_idx   = (int32)(inputindex + disp_sample_step);

    if(end_idx <= start_idx)
      end_idx = start_idx + 1;

    if(start_idx > last)
      break;

    if(end_idx > (last + 1))
      end_idx = last + 1;

    //v1.01d3: the mean of the positions in 1/16 pixel (12 bit record)
    for(i = start_idx, sum = 0, cnt = 0; i < end_idx; i++, cnt++)
      sum += scope_get_y_sample16(settings, i);

    //Rounded mean, to whole pixels as scope_get_y_sample does it (448 - truncated height)
    y = (((sum + (cnt / 2)) / cnt) + 15) >> 4;

    if(settings->noftracepoints < TRACE_POINTS_MAX)
    {
      tracepoints->x = xpos;
      tracepoints->y = y;
      tracepoints++;
      settings->noftracepoints++;
    }

    if(xpos != disp_xstart)
      scope_trace_line(xpos - 1, lasty, xpos, y);
    else
      scope_trace_pixel(xpos, y);

    lasty = y;
  }
}

//v1.00v8: Auto trace: with more than one sample per pixel Peak (every pixel shows the minimum and the maximum of its
//samples, no spike is lost), otherwise Linear (the samples joined with lines)
#if 0     //v1.01d5: Auto draws Sin x with fewer samples than pixels (Settings > Display > Auto trace with Sin x)
void scope_display_channel_auto_trace(PCHANNELSETTINGS settings)
{
  if(disp_sample_step > 1.0)
    scope_display_channel_peak_trace(settings);
  else
    scope_display_channel_linear_trace_old(settings);
}
#endif

void scope_display_channel_auto_trace(PCHANNELSETTINGS settings)
{
  if(disp_sample_step > 1.0)
    scope_display_channel_peak_trace(settings);
  else if(scopesettings.autosinx_off || fpga_hw_peak_on)
    scope_display_channel_linear_trace_old(settings);
  else
    scope_display_channel_sinc_trace(settings);
}

//v1.00v8: Sin(x)/x trace: with fewer samples than pixels the points between the samples are worked out with a Lanczos
//windowed sinc (8 samples around the point, 32 sub sample phases, Q14 coefficients), so a sine near the sample rate
//limit is drawn as a sine and not as a chain of straight lines. With more samples than pixels it is the Auto trace.
//v1.01d5: 128 sub sample phases (was 32): with 25 or more pixels per sample the 32 phases gave small steps
#define SINC_TAPS       8
//#define SINC_PHASES    32
#define SINC_PHASES     128
#define SINC_PHASE_BITS 7       //log2(SINC_PHASES)
#define SINC_SHIFT      14
#define SINC_POS_BITS   22      //v1.01d5: position in samples as Q22 (step < 1, x < 1024: fits 32 bits unsigned)

static int16 sinc_lut[SINC_PHASES][SINC_TAPS];
static uint8 sinc_ready = 0;

//No math library is linked: sine by range reduction to -pi/2 .. pi/2 and a Taylor series (error below 1e-7)
static double sinc_sin(double x)
{
  double x2, r;
  int32  k;

  //To -pi .. pi
  k  = (int32)(x / (2.0 * M_PI));
  x -= k * 2.0 * M_PI;

  if(x > M_PI)
    x -= 2.0 * M_PI;
  else if(x < -M_PI)
    x += 2.0 * M_PI;

  //sin(pi - x) = sin(x)
  if(x > (M_PI / 2.0))
    x = M_PI - x;
  else if(x < -(M_PI / 2.0))
    x = -M_PI - x;

  x2 = x * x;
  r  = x * (1.0 - (x2 / 6.0) * (1.0 - (x2 / 20.0) * (1.0 - (x2 / 42.0) * (1.0 - (x2 / 72.0) * (1.0 - (x2 / 110.0))))));

  return(r);
}

static void scope_sinc_init(void)
{
  int32  p, t, sum, c;
  double d, w, pd;

  for(p=0;p<SINC_PHASES;p++)
  {
    double frac = (double)p / SINC_PHASES;
    double v[SINC_TAPS], total = 0.0;

    //Tap t is the sample at floor(position) + t - 3, d its distance from the point
    for(t=0;t<SINC_TAPS;t++)
    {
      d = (double)(t - 3) - frac;

      if((d > -0.000001) && (d < 0.000001))
        w = 1.0;
      else if((d <= -4.0) || (d >= 4.0))
        w = 0.0;
      else
      {
        pd = M_PI * d;
        w  = (sinc_sin(pd) / pd) * (sinc_sin(pd / 4.0) / (pd / 4.0));
      }

      v[t]   = w;
      total += w;
    }

    //Normalised to a gain of one (Q14), the rounding rest on the biggest tap
    for(t=0,sum=0;t<SINC_TAPS;t++)
    {
      c = (int32)((v[t] / total) * (1 << SINC_SHIFT) + ((v[t] >= 0.0) ? 0.5 : -0.5));
      sinc_lut[p][t] = (int16)c;
      sum += c;
    }

    sinc_lut[p][3 + ((p >= (SINC_PHASES / 2)) ? 1 : 0)] += (int16)((1 << SINC_SHIFT) - sum);
  }

  sinc_ready = 1;
}

void scope_display_channel_sinc_trace(PCHANNELSETTINGS settings)
{
  static int32 ys[760];
  register PDISPLAYPOINTS tracepoints = settings->tracepoints;
  int32  i, n, idx, last, x, ip, ph, y, lasty = 0, t;
  int32  acc;
  //double pos;
  uint32 step_q, pos_q;     //v1.01d5: the sample position in Q22 instead of double (no soft float per pixel)

  //Enough samples per pixel: nothing to interpolate
  if(disp_sample_step >= 1.0)
  {
    scope_display_channel_auto_trace(settings);
    return;
  }

  //v1.01d5: a hardware peak detect record holds min / max pairs, not samples in time: no filter over it
  if(fpga_hw_peak_on)
  {
    scope_display_channel_linear_trace_old(settings);
    return;
  }

  if(!sinc_ready)
    scope_sinc_init();

  //The screen positions of the samples on screen, 3 before and 5 after for the filter, at the buffer ends the end sample
  n = (int32)((disp_xend - disp_xstart) * disp_sample_step) + SINC_TAPS + 2;

  if(n > (int32)(sizeof(ys) / sizeof(ys[0])))
    n = sizeof(ys) / sizeof(ys[0]);

  last = (int32)fpgasettings.totalsamples - 1;

  for(i=0;i<n;i++)
  {
    idx = disp_first_sample - 3 + i;

    if(idx < 0)
      idx = 0;
    else if(idx > last)
      idx = last;

    ys[i] = scope_get_y_sample16(settings, idx);    //v1.01d3: 1/16 pixel
  }

  settings->noftracepoints = 0;

  step_q = (uint32)(disp_sample_step * (double)(1 << SINC_POS_BITS) + 0.5);     //v1.01d5

  for(x=disp_xstart;x<=disp_xend;x++)
  {
    //v1.01d5: the whole samples and the phase from the bits of the Q22 position (was double)
    //pos = (x - disp_xstart) * disp_sample_step;
    //ip  = (int32)pos;
    //ph  = (int32)((pos - ip) * SINC_PHASES);
    pos_q = (uint32)(x - disp_xstart) * step_q;
    ip    = (int32)(pos_q >> SINC_POS_BITS);
    ph    = (int32)((pos_q >> (SINC_POS_BITS - SINC_PHASE_BITS)) & (SINC_PHASES - 1));

    if(ph >= SINC_PHASES)
      ph = SINC_PHASES - 1;

    if((ip + SINC_TAPS) > n)
      break;

    for(t=0,acc=0;t<SINC_TAPS;t++)
      acc += sinc_lut[ph][t] * ys[ip + t];

    //1/16 pixel, then whole pixels as scope_get_y_sample does it (448 - truncated height)
    y = (((acc + (1 << (SINC_SHIFT - 1))) >> SINC_SHIFT) + 15) >> 4;

    //The same limits as the samples (overshoot of the filter stays on the trace area)
    if(y < 49)
      y = 49;
    else if(y > 448)
      y = 448;

    if(settings->noftracepoints < TRACE_POINTS_MAX)
    {
      tracepoints->x = x;
      tracepoints->y = y;
      tracepoints++;
      settings->noftracepoints++;
    }

    if(x != disp_xstart)
      scope_trace_line(x - 1, lasty, x, y);

    lasty = y;
  }
}

//v1.00w4: old Pro (only the upper and lower envelope lines) kept for reference
#if 0
void scope_display_channel_pro_trace(PCHANNELSETTINGS settings)//3
{
    double inputindex = disp_first_sample;
    register int32 xpos = disp_xstart;

    register PDISPLAYPOINTS tracepoints = settings->tracepoints;

    //v1.00w0: with one sample per pixel or less the same sample was used on several pixels (stair steps), there is
    //no envelope to draw then, so the trace is Linear
    if(disp_sample_step <= 1.0)
    {
      scope_display_channel_linear_trace_old(settings);
      return;
    }

    settings->noftracepoints = 0;

    int32 last_ymin = 0, last_ymax = 0;
    int first_pixel = 1;

    for (; xpos < disp_xend; xpos++)
    {
        int32 sample_max = INT32_MIN;
        int32 sample_min = INT32_MAX;

        // Rozsah vzoriek pre tento pixel
        double end_index = inputindex + disp_sample_step;
        int start_idx = (int)inputindex;
        int end_idx_int = (int)end_index;

        if (end_idx_int == start_idx) end_idx_int++; // aspoň jedna vzorka

        //v1.00w0: never read past the end of the record
        if (start_idx >= (int32)fpgasettings.totalsamples) break;
        if (end_idx_int > (int32)fpgasettings.totalsamples) end_idx_int = fpgasettings.totalsamples;

        // Peak-detector
        for (int i = start_idx; i < end_idx_int; i++)
        {
            int32 s = scope_get_y_sample(settings, i);
            if (s > sample_max) sample_max = s;
            if (s < sample_min) sample_min = s;
        }

        // Ulož body do tracepoints
        tracepoints->x = xpos;
        tracepoints->y = sample_max;
        tracepoints++;
        tracepoints->x = xpos;
        tracepoints->y = sample_min;
        tracepoints++;
        settings->noftracepoints += 2;

        // Profesionálne vykreslenie:
        // Spoj min-max segment s predchádzajúcim pixelom
        if (!first_pixel)
        {   // Horná línia
            scope_trace_line(xpos - 1, last_ymax, xpos, sample_max);
            // Dolná línia
            scope_trace_line(xpos - 1, last_ymin, xpos, sample_min);
        }
        else first_pixel = 0;

        last_ymax = sample_max;
        last_ymin = sample_min;

        inputindex += disp_sample_step;
    }
}
#endif

//v1.00w4: Pro trace. More than one sample per pixel: the band between the minimum and the maximum of every pixel is
//filled with a dimmed channel colour (the envelope, joined to the neighbour pixels like Peak), and the mean of the
//samples is drawn over it as a line in the full colour. One sample per pixel or less: Linear.
extern DISPLAYDATA displaydata;     //display_lib.c (current foreground colour)

void scope_display_channel_pro_trace(PCHANNELSETTINGS settings)//3
{
  static int16 pmin[730], pmax[730], pmean[730];
  double inputindex = disp_first_sample;
  register PDISPLAYPOINTS tracepoints = settings->tracepoints;
  int32  last = (int32)fpgasettings.totalsamples - 1;
  int32  xpos, n, k, start_idx, end_idx, i, s, smin, smax, sum, cnt;
  uint16 color, dim;

  if(disp_sample_step <= 1.0)
  {
    scope_display_channel_linear_trace_old(settings);
    return;
  }

  settings->noftracepoints = 0;

  //Min, max and mean per pixel
  for(xpos = disp_xstart, n = 0; (xpos < disp_xend) && (n < 730); xpos++, n++, inputindex += disp_sample_step)
  {
    start_idx = (int32)inputindex;
    end_idx   = (int32)(inputindex + disp_sample_step);

    if(end_idx <= start_idx)
      end_idx = start_idx + 1;

    if(start_idx > last)
      break;

    if(end_idx > (last + 1))
      end_idx = last + 1;

    //The envelope includes the last sample of the previous pixel (no gaps on steep edges)
    smin = smax = scope_get_y_sample(settings, (xpos != disp_xstart) ? (start_idx - 1) : start_idx);

    for(i = start_idx, sum = 0, cnt = 0; i < end_idx; i++, cnt++)
    {
      s = scope_get_y_sample(settings, i);
      sum += s;

      if(s > smax) smax = s;
      if(s < smin) smin = s;
    }

    pmin[n]  = smin;
    pmax[n]  = smax;
    pmean[n] = (sum + (cnt / 2)) / cnt;

    if(settings->noftracepoints <= (TRACE_POINTS_MAX - 2))
    {
      tracepoints->x = xpos;
      tracepoints->y = smax;
      tracepoints++;
      tracepoints->x = xpos;
      tracepoints->y = smin;
      tracepoints++;
      settings->noftracepoints += 2;
    }
  }

  //The colour set by the caller (channel colour, red on overload) and 3/8 of it for the band (RGB565)
  color = displaydata.fg_color;
  dim   = ((color >> 2) & 0x39E7) + ((color >> 3) & 0x18E3);

  displaydata.fg_color = dim;

  for(k = 0; k < n; k++)
    display_draw_vert_line(disp_xstart + k, pmin[k], pmax[k]);

  displaydata.fg_color = color;

  for(k = 1; k < n; k++)
    scope_trace_line(disp_xstart + k - 1, pmean[k - 1], disp_xstart + k, pmean[k]);

  if(n == 1)
    scope_trace_pixel(disp_xstart, pmean[0]);
}
//==============================================================================

void scope_display_channel_sinx_trace1(PCHANNELSETTINGS settings)
{
    /*
  double inputindex;

  register int32 previousindex;
  register int32 currentindex;
  register int32 sample1 = 0;
  register int32 sample2 = 0;
  register uint32 lastx = disp_xstart;
  register uint32 xpos = disp_xstart + 1;
*/
  //register PDISPLAYPOINTS tracepoints = settings->tracepoints;

  //Set the trace color for the current channel if overload change to red
  if (settings->ADoverload)display_set_fg_color(RED_COLOR); 
        else display_set_fg_color(settings->color);

  //Get the processed sample
 // sample1 = scope_get_y_sample(settings, disp_first_sample);
  /*
  
    int pole[N];
   int sincpole[N];  // Array for interpolated signal (same size as input)

    for (int i = 0; i < N; i++) {
        //pole[i] = scope_get_y_sample(settings, disp_first_sample+i); // Predpokladáme signál 50 Hz
        pole[i] = scope_get_y_sample(settings, i); 
        //pole[i] = 200-(scopesettings.channel1.tracebuffer[i] - 128);
    }

    // Time points for the interpolated signal (700 samples)
    double t_interp[N];
    for (int i = 0; i < N; i++) {
        t_interp[i] = (double)i / (N - 1) * 400;  // Scale to [0, 400]
    }

    // Time points for the sampled signal (scaled to [0, 400])
    double t_sampled[N];
    for (int i = 0; i < N; i++) {
        t_sampled[i] = (double)i / (N - 1) * 400;  // Scale to [0, 400]
    }

    // Perform sinc interpolation
    sinc_interpolation(t_interp, t_sampled, pole, sincpole, N);

    //display_draw_horz_line(uint32 ypos, uint32 xstart, uint32 xend);
    
    for (int i = 20; i < N; i++) {
        //printf("t_interp[%d] = %f, sincpole[%d] = %f\n", i, t_interp[i], i, sincpole[i]);
        
        display_draw_horz_line(sincpole[i], i, i);
        //display_draw_horz_line(pole[i], i, i);
        //display_draw_horz_line(i+50, i, i);
        //display_draw_horz_line(i+100, i, i+1);
    }
   */ 
    /*
    // Výpis pôvodného signálu
    printf("Original Signal (700 samples):\n");
    for (int i = 0; i < N; i++) {
        printf("t_sampled[%d] = %f, pole[%d] = %f\n", i, t_sampled[i], i, pole[i]);
    }

    // Výpis interpolovaného signálu
    printf("\nInterpolated Signal (Sinc Interpolation):\n");
    for (int i = 0; i < INTERPOLATED_SIZE; i++) {
        printf("t_interp[%d] = %f, sincpole[%d] = %f\n", i, t_interp[i], i, sincpole[i]);
    }
*/
    
  
  
}

//--------------------------------------------------------------------------------

//﻿#define FIR_PHASES 16

const uint8 fir_lut[16][2] =
{
    {255,   0},
    {239,  16},
    {223,  32},
    {207,  48},
    {191,  64},
    {175,  80},
    {159,  96},
    {143, 112},
    {127, 128},
    {111, 144},
    { 95, 160},
    { 79, 176},
    { 63, 192},
    { 47, 208},
    { 31, 224},
    { 15, 240},
};
int32 scope_get_y_sample_fir(PCHANNELSETTINGS settings, double sample_pos)
{
    int idx = (int)sample_pos;
    double frac = sample_pos - idx;

    int phase = (int)(frac * 16);
    if (phase >= 16) phase = 16 - 1;

    int32 s0 = scope_get_y_sample(settings, idx);
    int32 s1 = scope_get_y_sample(settings, idx + 1);

    int32 acc =
        s0 * fir_lut[phase][0] +
        s1 * fir_lut[phase][1];

    return acc >> 8;
}
void scope_display_channel_sinx_trace(PCHANNELSETTINGS settings)
{
    //double inputindex = disp_first_sample;
    double inputindex = 0.0;
    double disp_sample_step = 0.25;

    int32 lastx = disp_xstart;
    int32 xpos  = disp_xstart + 1;

    int32 lasty = scope_get_y_sample_fir(settings, inputindex);

    inputindex += disp_sample_step;

    for (; xpos < disp_xend; xpos++)
    {
        int32 ycur = scope_get_y_sample_fir(settings, inputindex);

        display_draw_line(lastx, lasty, xpos, ycur);

        lastx = xpos;
        lasty = ycur;
        inputindex += disp_sample_step;
    }
}

//------------------------------------
/*
//#define FIR_TAPS   9
//#define FIR_PHASES 16

const int16 sinc_fir_lut[16][9] =
{
// phase 0.0 
{   0,   -4,   18,  -56,  256,  -56,   18,   -4,    0 },
// phase 1/16 
{  -1,   -6,   25,  -68,  250,  -44,   13,   -3,    0 },
//phase 2/16 
{  -2,   -7,   31,  -78,  243,  -34,    9,   -2,    0 },
// phase 3/16
{  -2,   -8,   35,  -87,  235,  -25,    6,   -1,    0 },
// phase 4/16 
{  -3,   -8,   38,  -94,  226,  -17,    3,   -1,    0 },
// phase 5/16
{  -3,   -9,   40, -100,  217,  -10,    1,    0,    0 },
// phase 6/16
{  -3,   -9,   41, -104,  207,   -4,    0,    0,    0 },
// phase 7/16
{  -3,   -9,   41, -107,  198,    1,   -1,    0,    0 },
// phase 8/16 
{  -3,   -9,   40, -109,  188,    6,   -2,    1,    0 },
// phase 9/16 
{  -3,   -9,   38, -109,  179,   10,   -2,    1,    0 },
// phase 10/16 
{  -2,   -8,   35, -108,  169,   14,   -3,    1,    0 },
// phase 11/16 
{  -2,   -7,   31, -106,  160,   18,   -3,    1,    0 },
// phase 12/16 
{  -1,   -6,   26, -103,  151,   21,   -4,    1,    0 },
// phase 13/16 
{  -1,   -5,   21,  -99,  143,   24,   -4,    1,    0 },
// phase 14/16 
{   0,   -4,   16,  -94,  135,   27,   -5,    1,    0 },
// phase 15/16
{   0,   -3,   11,  -89,  128,   29,   -5,    1,    0 },
};

int32 scope_get_y_sample_fir(PCHANNELSETTINGS settings, double sample_pos)
{
    int center = (int)sample_pos;
    double frac = sample_pos - center;

    int phase = (int)(frac * 16);
    if (phase >= 16) phase = 16 - 1;

    int32 acc = 0;

    for (int i = 0; i < 9; i++)
    {
        int idx = center + i - (9 / 2);
        //if (idx < 0 || idx >= settings->samplecount)
          if (idx < 0 || idx >= scopesettings.samplecount)
            continue;

        int32 s = scope_get_y_sample(settings, idx);
        acc += s * sinc_fir_lut[phase][i];
    }

    return acc >> 8;   // normalizácia
}
void scope_display_channel_sinx_trace(PCHANNELSETTINGS settings)
{
    double inputindex = disp_first_sample;

    int32 lastx = disp_xstart;
    int32 xpos  = disp_xstart + 1;

    PDISPLAYPOINTS tracepoints = settings->tracepoints;

    int32 lasty = scope_get_y_sample_fir(settings, inputindex);

    tracepoints->x = lastx;
    tracepoints->y = lasty;
    tracepoints++;
    settings->noftracepoints = 1;

    inputindex += disp_sample_step;

    for (; xpos < disp_xend; xpos++)
    {
        int32 ycur = scope_get_y_sample_fir(settings, inputindex);

        tracepoints->x = xpos;
        tracepoints->y = ycur;
        tracepoints++;
        settings->noftracepoints++;

        display_draw_line(lastx, lasty, xpos, ycur);

        lastx = xpos;
        lasty = ycur;
        inputindex += disp_sample_step;
    }
}



*/
//----------------------------------------------------------------------------------------------------------------------------------
/*
inline double sinc(double x)
{
    if (x == 0.0) return 1.0;
    return sin(M_PI * x) / (M_PI * x);
}

int32 scope_get_y_sample_sinc(PCHANNELSETTINGS settings, double sample_pos)
{
    int center = (int)sample_pos;
    double frac = sample_pos - center;

    double acc = 0.0;

    // ±4 vzorky
    for (int i = -4; i <= 4; i++)
    {
        int idx = center + i;
        //if (idx < 0 || idx >= settings->samplecount)
          if (idx < 0 || idx >= 3000)
            continue;

        double s = (double)scope_get_y_sample(settings, idx);
        acc += s * sinc((double)i - frac);
    }

    return (int32)acc;
}
void scope_display_channel_sinx_trace(PCHANNELSETTINGS settings)
{
    double inputindex = disp_first_sample;

    int32 lastx = disp_xstart;
    int32 xpos  = disp_xstart + 1;

    PDISPLAYPOINTS tracepoints = settings->tracepoints;

    // prvý bod
    int32 lasty = scope_get_y_sample_sinc(settings, inputindex);

    tracepoints->x = lastx;
    tracepoints->y = lasty;
    tracepoints++;
    settings->noftracepoints = 1;

    inputindex += disp_sample_step;

    for (; xpos < disp_xend; xpos++)
    {
        int32 ycur = scope_get_y_sample_sinc(settings, inputindex);

        tracepoints->x = xpos;
        tracepoints->y = ycur;
        tracepoints++;
        settings->noftracepoints++;

        // šikmá úsečka – teraz už HLADKÁ
        display_draw_line(lastx, lasty, xpos, ycur);

        lastx = xpos;
        lasty = ycur;

        inputindex += disp_sample_step;
    }
}

*/
//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_cursor_measurements(void)
{
  uint32 height = 5;//5
  uint32 ch1ypos = 54;//52
  uint32 ch2ypos = 54;//52
  uint32 delta;
  char   displaytext[10];

  //Check if need to do anything here
  if(scopesettings.timecursorsenable || (scopesettings.voltcursorsenable && (scopesettings.channel1.enable || scopesettings.channel2.enable)))
  {
    //Check if time cursor is enabled
    if(scopesettings.timecursorsenable)
    {
      //Add height for two text lines
      height += 28;//32  30

      //Shift the voltage text positions down
      ch1ypos += 30;
      ch2ypos += 30;//32
    }

    //Check if volt cursor is enabled
    if(scopesettings.voltcursorsenable)
    {
      //Check if channel 1 is enabled
      if(scopesettings.channel1.enable)
      {
        //Add height for one text line
        height += 50;//16  48

        //Shift the channel 2 voltage text down
        ch2ypos += 50;//16  48 
      }

      //Check if channel 2 is enabled
      if(scopesettings.channel2.enable)
      {
        //Add height for one text line
        height += 50;//16  48 52
      }
    }

    //Set gray background for the cursor measurements
    display_set_fg_color(GREY_COLOR);

    //Draw rounded rectangle depending on what is enabled.
    display_fill_rounded_rect(25, 49, 88, height, 2);//5   47

    //Use white text and font_0
    display_set_fg_color(WHITE_COLOR);
    display_set_font(&font_0);

    //Check if time cursor is enabled
    if(scopesettings.timecursorsenable)
    {
      //Time texts are always on the top two lines
      //Get the time delta based on the cursor positions
      delta = scopesettings.timecursor2position - scopesettings.timecursor1position;

      //Get the time calculation data for this time base setting.
      PSCREENTIMECALCDATA tcd = (PSCREENTIMECALCDATA)&screen_time_calc_data[scopesettings.timeperdiv];

      //For the time multiply with the scaling factor and display based on the time scale
      delta *= tcd->mul_factor;

      //Format the time for displaying
      scope_print_value(displaytext, delta, tcd->time_scale, "T ", "s");
      display_text(30, 50, displaytext);//10 52

      //Calculate the frequency for this time. Need to adjust for it to stay within 32 bits
      delta /= 10;
      delta = 1000000000 / delta;

      //Format the frequency for displaying
      scope_print_value(displaytext, delta, tcd->freq_scale, "F ", "Hz");
      display_text(30, 66, displaytext);//10 68
    }

    //Check if volt cursor is enabled
    if(scopesettings.voltcursorsenable)
    {
      PVOLTCALCDATA vcd;
      int16        Y_1;
      int16        Y_2;
      int32        Y1;
      int32        Y2;
      uint32       dY;

      //Get the volts delta based on the cursor positions
      delta = scopesettings.voltcursor2position - scopesettings.voltcursor1position;

      //Check if channel 1 is enabled
      if(scopesettings.channel1.enable)
      {
        //Use yellow text for font_0
        display_set_fg_color(CHANNEL1_COLOR);
        //display_set_font(&font_0);
        
        //Get the volts Y_1 based on the cursor position
#if 0     //v1.01f1: 449 gave one pixel more than the trace (a sample of height h is drawn on 448 - h)
        Y_1 = 449 - scopesettings.voltcursor1position - scopesettings.channel1.traceposition;//447
#endif
        Y_1 = 448 - scopesettings.voltcursor1position - scopesettings.channel1.traceposition;
        //Get the volts Y_2 based on the cursor position
#if 0     //v1.01f1: 449 gave one pixel more than the trace (a sample of height h is drawn on 448 - h)
        Y_2 = 449 - scopesettings.voltcursor2position - scopesettings.channel1.traceposition;//447
#endif
        Y_2 = 448 - scopesettings.voltcursor2position - scopesettings.channel1.traceposition;
        
        //Calculate the voltage based on the channel 1 settings
        vcd = (PVOLTCALCDATA)&volt_calc_data[scopesettings.channel1.magnification][scopesettings.channel1.displayvoltperdiv];

        //Multiply with the scaling factor for the channel 1 settings
        Y1 = Y_1 * vcd->mul_factor;
        Y2 = Y_2 * vcd->mul_factor;
        dY = delta * vcd->mul_factor;

        
        //Check if measures is V or A
        if(scopesettings.channel1.V_A == 0)
        {   //Channel 1 text has a variable position
            //Format the voltage for displaying
            scope_print_value(displaytext, Y1, vcd->volt_scale, "Y1 ", "V");
            display_text(30, ch1ypos, displaytext);
            scope_print_value(displaytext, Y2, vcd->volt_scale, "Y2 ", "V");
            display_text(30, ch1ypos+32, displaytext);
        
            //Use orange text for font_0
            display_set_fg_color(ORANGE_COLOR);
            scope_print_value(displaytext, dY, vcd->volt_scale, "dY ", "V");
            display_text(30, ch1ypos+16, displaytext);
        }
        else
        {
            scope_print_value(displaytext, Y1, vcd->volt_scale, "Y1 ", "A");
            display_text(30, ch1ypos, displaytext);
            scope_print_value(displaytext, Y2, vcd->volt_scale, "Y2 ", "A");
            display_text(30, ch1ypos+32, displaytext);
        
            //Use orange text for font_0
            display_set_fg_color(ORANGE_COLOR);
            scope_print_value(displaytext, dY, vcd->volt_scale, "dY ", "A");
            display_text(30, ch1ypos+16, displaytext);
        }
      }
    //************************************************************************************************
      //Check if channel 2 is enabled
      if(scopesettings.channel2.enable)
      {
        //Use blue text for font_0
        display_set_fg_color(CHANNEL2_COLOR);
        //display_set_font(&font_0);
        
        //Get the volts Y_1 based on the cursor position
#if 0     //v1.01f1: 449 gave one pixel more than the trace (a sample of height h is drawn on 448 - h)
        Y_1 = 449 - scopesettings.voltcursor1position - scopesettings.channel2.traceposition;//447
#endif
        Y_1 = 448 - scopesettings.voltcursor1position - scopesettings.channel2.traceposition;
        //Get the volts Y_2 based on the cursor position
#if 0     //v1.01f1: 449 gave one pixel more than the trace (a sample of height h is drawn on 448 - h)
        Y_2 = 449 - scopesettings.voltcursor2position - scopesettings.channel2.traceposition;
#endif
        Y_2 = 448 - scopesettings.voltcursor2position - scopesettings.channel2.traceposition;
        
        //Calculate the voltage based on the channel 2 settings
        vcd = (PVOLTCALCDATA)&volt_calc_data[scopesettings.channel2.magnification][scopesettings.channel2.displayvoltperdiv];

        //Multiply with the scaling factor for the channel 2 settings
        Y1 = Y_1 * vcd->mul_factor;
        Y2 = Y_2 * vcd->mul_factor;
        dY = delta * vcd->mul_factor;

        
        //Check if measures is V or A
        if(scopesettings.channel2.V_A == 0)    
        {   //Channel 2 text has a variable position
            //Format the voltage for displaying
            scope_print_value(displaytext, Y1, vcd->volt_scale, "Y1 ", "V");
            display_text(30, ch2ypos, displaytext);
            scope_print_value(displaytext, Y2, vcd->volt_scale, "Y2 ", "V");
            display_text(30, ch2ypos+32, displaytext);
            
            //Use magenta blue text for font_0
            display_set_fg_color(0x9999FF);
            scope_print_value(displaytext, dY, vcd->volt_scale, "dY ", "V");
            display_text(30, ch2ypos+16, displaytext);
        }
        else 
        {   scope_print_value(displaytext, Y1, vcd->volt_scale, "Y1 ", "A");
            display_text(30, ch2ypos, displaytext);
            scope_print_value(displaytext, Y2, vcd->volt_scale, "Y2 ", "A");
            display_text(30, ch2ypos+32, displaytext);
            
            //Use magenta blue text for font_0
            display_set_fg_color(0x9999FF);
            scope_print_value(displaytext, dY, vcd->volt_scale, "dY ", "A");
            display_text(30, ch2ypos+16, displaytext);
        }
        
        
        
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_measurements(void)
{
  //Check if channel1 is active and hide measurements is 0-off and set short time base 
  if((scopesettings.channel1.enable||scopesettings.ref1||scopesettings.ref2||scopesettings.ref3||scopesettings.ref4)
    &&(!scopesettings.hide_values_CH1)&&(!scopesettings.long_mode))
  {
    //Display the enabled measurements if it is active
    switch (scopesettings.source1_measures)
    {
      case 0: scope_display_channel_measurements(&scopesettings.channel1, scopesettings.measuresstate[0], 5, CHANNEL1_COLOR); break;
      case 1: scope_display_channel_measurements(&scopesettings.ch_ref1,  scopesettings.measuresstate[0], 5, scopesettings.ch_ref1.color); break;
      case 2: scope_display_channel_measurements(&scopesettings.ch_ref2,  scopesettings.measuresstate[0], 5, scopesettings.ch_ref2.color); break;
      case 3: scope_display_channel_measurements(&scopesettings.ch_ref3,  scopesettings.measuresstate[0], 5, scopesettings.ch_ref3.color); break;
      case 4: scope_display_channel_measurements(&scopesettings.ch_ref4,  scopesettings.measuresstate[0], 5, scopesettings.ch_ref4.color); break;
      default: scope_display_channel_measurements(&scopesettings.channel1, scopesettings.measuresstate[0], 5, CHANNEL1_COLOR); break;
    }
  }

  //Check if channel2 is active and hide measurements is 0-off and set short time base 
  if((scopesettings.channel2.enable||scopesettings.ref5||scopesettings.ref6||scopesettings.ref7||scopesettings.ref8)
    &&(!scopesettings.hide_values_CH2)&&(!scopesettings.long_mode))
  {
    //Display the enabled measurements if it is active
    switch (scopesettings.source2_measures)
    {
      case 0: scope_display_channel_measurements(&scopesettings.channel2, scopesettings.measuresstate[1], 366, CHANNEL2_COLOR); break;
      case 1: scope_display_channel_measurements(&scopesettings.ch_ref5,  scopesettings.measuresstate[1], 366, scopesettings.ch_ref5.color); break;
      case 2: scope_display_channel_measurements(&scopesettings.ch_ref6,  scopesettings.measuresstate[1], 366, scopesettings.ch_ref6.color); break;
      case 3: scope_display_channel_measurements(&scopesettings.ch_ref7,  scopesettings.measuresstate[1], 366, scopesettings.ch_ref7.color); break;
      case 4: scope_display_channel_measurements(&scopesettings.ch_ref8,  scopesettings.measuresstate[1], 366, scopesettings.ch_ref8.color); break;
      default: scope_display_channel_measurements(&scopesettings.channel2, scopesettings.measuresstate[1], 366, CHANNEL2_COLOR); break;
    }
  }
  
}

//----------------------------------------------------------------------------------------------------------------------------------

const MEASUREMENTFUNCTION measurementfunctions[12] =
{
  scope_display_vmax,
  scope_display_vmin,
  scope_display_vavg,
  scope_display_vrms,
  scope_display_vpp,
  scope_display_vp,
  scope_display_freq,
  scope_display_cycle,
  scope_display_time_plus,
  scope_display_time_min,
  scope_display_duty_plus,
  scope_display_duty_min
};

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_channel_measurements(PCHANNELSETTINGS settings, uint8 *measuresstate, uint32 xstart, uint32 color)
{
  int i;
  int x,xe,y;

  x  = xstart;
  xe = xstart + 359;
  y  = 426; //456 move up - long base
  
  //Process the twelve possible measurements for this channel
  for(i=0;i<12;i++)
  {
    //Check if the current one is enabled
    if(measuresstate[i])
    {
      //v1.00s4: transparent measurements (Settings > Display): only outlines, the signal stays visible through the tile
      if(scopesettings.transparentmeasures)
      {
        //Grey outline of the tile and the name in the channel color
        display_set_fg_color(GREY_COLOR);
        display_draw_rounded_rect(x, y, 118, 22, 2);

        display_set_fg_color(color);
        display_set_font(&font_0);
        display_text(x + 6, y + 3, (char *)measurement_names[i]);
      }
      else
      {
      //Set gray background for the measurements tile
      display_set_fg_color(GREY_COLOR);

      //Fill rounded rectangle for the tile
      display_fill_rounded_rect(x, y, 118, 22, 2);

      //Set the channel color for the name part
      display_set_fg_color(color);
      
      //Fill rounded rectangle for the name part
      display_fill_rounded_rect(x + 3, y + 3, 45, 16, 2);
      
      //Use black text and font_0 for the name
      display_set_fg_color(BLACK_COLOR);
      display_set_font(&font_0);
      display_text(x + 6, y + 3, (char *)measurement_names[i]);
      }

      //Measurement in white text
      display_set_fg_color(WHITE_COLOR);
      
      //Erase any previous text
      measurementtext[0] = 0;
      
      //Display the data for this measurement
      measurementfunctions[i](settings);
      
      //Display the formated data
      display_text(x + 55, y + 3, measurementtext);

      //Select next column
      x += 120;
      
      //Check if past the last for this row
      if(x > xe)
      {
        //Back to beginning of the rows
        x = xstart;
        
        //Up to the row above
        y -= 24;
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.01d3: Vmax, Vmin, Vavg, Vrms, Vpp and Vp from the 12 bit measurements (acal_meas) of the live record when there
//are some, from the 8 bit ones otherwise (waveform view, roll)
void scope_display_vmax(PCHANNELSETTINGS settings)
{
  const ACALMEAS *m = acal_meas_for(settings);

  if(m)
  {
    scope_display_voltage16(settings, m->max16 - 2048);
    return;
  }

  //For the maximum take of the center ADC value
  scope_display_voltage(settings, settings->max - 128);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_vmin(PCHANNELSETTINGS settings)
{
  const ACALMEAS *m = acal_meas_for(settings);

  if(m)
  {
    scope_display_voltage16(settings, m->min16 - 2048);
    return;
  }

  //For the minimum take of the center ADC value
  scope_display_voltage(settings, settings->min - 128);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_vavg(PCHANNELSETTINGS settings)
{
  const ACALMEAS *m = acal_meas_for(settings);

  if(m)
  {
    scope_display_voltage16(settings, m->avg16 - 2048);
    return;
  }

  //For the average take of the center ADC value
  scope_display_voltage(settings, settings->average - 128);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_vrms(PCHANNELSETTINGS settings)
{
  const ACALMEAS *m = acal_meas_for(settings);

  if(m)
  {
    scope_display_voltage16(settings, (int32)m->rms16);
    return;
  }

  //The rms has already been centered during the summation so use it as is
  scope_display_voltage(settings, settings->rms);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_vpp(PCHANNELSETTINGS settings)
{
  const ACALMEAS *m = acal_meas_for(settings);

  if(m)
  {
    scope_display_voltage16(settings, m->pp16);
    return;
  }

  //For the peak peak just use the value as is
  scope_display_voltage(settings, settings->peakpeak);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_vp(PCHANNELSETTINGS settings)
{
  const ACALMEAS *m = acal_meas_for(settings);

  //Determine the two absolute extremes
  int32 min = 128 - settings->min;
  int32 max = settings->max - 128;

  if(m)
  {
    min = 2048 - m->min16;
    max = m->max16 - 2048;

    scope_display_voltage16(settings, (min > max) ? min : max);
    return;
  }
  
  //Display the biggest of the two
  if(min > max)
  {
    //Use the below the center value when it is the biggest
    scope_display_voltage(settings, min);
  }
  else
  {
    //Use the above the center value when it is the biggest
    scope_display_voltage(settings, max);
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_freq(PCHANNELSETTINGS settings)
{
  //v1.00z5: in the logger roll the frequency is in 10 uHz units (scope_roll_measurements)
  if(scope_roll_meas)
  {
    if(settings->frequencyvalid)
      scope_print_value(measurementtext, settings->frequency, 3, "", "Hz");
    else
      strcpy(measurementtext, "xxxHz");

    return;
  }

  if(settings->frequencyvalid)
  {
    //Format the frequency for displaying
    scope_print_value(measurementtext, settings->frequency, freq_calc_data[scopesettings.samplerate].freq_scale, "", "Hz");
  }
  else
  {
    strcpy(measurementtext, "xxxHz");
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_cycle(PCHANNELSETTINGS settings)
{
  //v1.00z5: in the logger roll the times are in 10 us units (scope_roll_measurements)
  if(scope_roll_meas)
  {
    if(settings->frequencyvalid)
      scope_print_value(measurementtext, settings->periodtime, 3, "", "s");
    else
      strcpy(measurementtext, "xxxs");

    return;
  }

  //Only when the frequency is valid calculate the time
  if(settings->frequencyvalid)
   // if((settings->frequencyvalid)||(settings->enable))
  {
    //Format the time for displaying
    scope_print_value(measurementtext, (((uint64)settings->periodtime * time_calc_data[scopesettings.samplerate].mul_factor) >> 16), time_calc_data[scopesettings.samplerate].time_scale, "", "s");
    //scope_print_value(measurementtext, ((uint64)settings->periodtime * time_calc_data[scopesettings.samplerate].mul_factor), time_calc_data[scopesettings.samplerate].time_scale, "", "s");
    
  }
  else
  {
    strcpy(measurementtext, "xxxs");
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_time_plus(PCHANNELSETTINGS settings)
{
  //v1.00z5: in the logger roll the times are in 10 us units (scope_roll_measurements)
  if(scope_roll_meas)
  {
    if(settings->frequencyvalid)
      scope_print_value(measurementtext, settings->hightime, 3, "", "s");
    else
      strcpy(measurementtext, "xxxs");

    return;
  }

  //Only when the frequency is valid calculate the time
  if(settings->frequencyvalid)
  {
    //Format the time for displaying
    scope_print_value(measurementtext, (((uint64)settings->hightime * time_calc_data[scopesettings.samplerate].mul_factor) >> 16), time_calc_data[scopesettings.samplerate].time_scale, "", "s");
    //scope_print_value(measurementtext, ((uint64)settings->hightime * time_calc_data[scopesettings.samplerate].mul_factor), time_calc_data[scopesettings.samplerate].time_scale, "", "s");
  }
  else
  {
    strcpy(measurementtext, "xxxs");
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_time_min(PCHANNELSETTINGS settings)
{
  //v1.00z5: in the logger roll the times are in 10 us units (scope_roll_measurements)
  if(scope_roll_meas)
  {
    if(settings->frequencyvalid)
      scope_print_value(measurementtext, settings->lowtime, 3, "", "s");
    else
      strcpy(measurementtext, "xxxs");

    return;
  }

  //Only when the frequency is valid calculate the time
  if(settings->frequencyvalid)
  {
    //Format the time for displaying
    scope_print_value(measurementtext, (((uint64)settings->lowtime * time_calc_data[scopesettings.samplerate].mul_factor) >> 16), time_calc_data[scopesettings.samplerate].time_scale, "", "s");
    //scope_print_value(measurementtext, ((uint64)settings->lowtime * time_calc_data[scopesettings.samplerate].mul_factor), time_calc_data[scopesettings.samplerate].time_scale, "", "s");
  }
  else
  {
    strcpy(measurementtext, "xxxs");
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_duty_plus(PCHANNELSETTINGS settings)
{
  char *buffer;
  
  //Only when the frequency is valid calculate the time
  if(settings->frequencyvalid)
  {
    //Format the time for displaying
    buffer = scope_print_decimal(measurementtext, (((uint64)settings->hightime * 1000) / settings->periodtime), 1, 0);
    
    //Add the duty cycle sign
    strcpy(buffer, "%"); 
  }
  else
  {
    strcpy(measurementtext, "xx%");
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_duty_min(PCHANNELSETTINGS settings)
{
  char *buffer;

  //Only when the frequency is valid calculate the time
  if(settings->frequencyvalid)
  {
    //Format the time for displaying
    buffer = scope_print_decimal(measurementtext, (((uint64)settings->lowtime * 1000) / settings->periodtime), 1, 0);

    //Add the duty cycle sign
    strcpy(buffer, "%");  
  }
  else
  {
    strcpy(measurementtext, "xx%");
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//Simple non optimized function for string copy that returns the position of the terminator
//----------------------------------------------------------------------------------------------------------------------------------

char *strcpy(char *dst, const char *src)
{
  while(*src)
  {
    *dst++ = *src++;
  }

  //Terminate the copy
  *dst = 0;

  return(dst);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_voltage(PCHANNELSETTINGS settings, int32 value)
{
  PVOLTCALCDATA vcd;
  int32         volts;
  
  //Calculate the voltage based on the channel settings
  vcd = (PVOLTCALCDATA)&volt_calc_data[settings->magnification][settings->displayvoltperdiv];

  //Adjust the data for the correct voltage per div setting
  volts = (value * settings->input_calibration[settings->samplevoltperdiv]) >> VOLTAGE_SHIFTER;

  //Scale the data based on the two volt per div settings when they differ
  if(settings->displayvoltperdiv != settings->samplevoltperdiv)
  {
    //Scaling factor is based on the two volts per division settings
    volts = (volts * vertical_scaling_factors[settings->displayvoltperdiv][settings->samplevoltperdiv]) / 10000;
  }
  
  //Multiply with the scaling factor for the channel settings
  volts *= vcd->mul_factor;

  //Format the voltage for displaying
  if(settings->V_A == 0) scope_print_value(measurementtext, volts, vcd->volt_scale, "", "V");
    else scope_print_value(measurementtext, volts, vcd->volt_scale, "", "A");
  
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.01d3: as scope_display_voltage with the value in 1/16 code (no truncation to whole screen units before the scaling)
void scope_display_voltage16(PCHANNELSETTINGS settings, int32 value16)
{
  PVOLTCALCDATA vcd;
  int64         v;

  vcd = (PVOLTCALCDATA)&volt_calc_data[settings->magnification][settings->displayvoltperdiv];

  v = (int64)value16 * settings->input_calibration[settings->samplevoltperdiv];

  if(settings->displayvoltperdiv != settings->samplevoltperdiv)
    v = (v * vertical_scaling_factors[settings->displayvoltperdiv][settings->samplevoltperdiv]) / 10000;

  v = (v * (int64)vcd->mul_factor) >> (VOLTAGE_SHIFTER + 4);

  if(settings->V_A == 0) scope_print_value(measurementtext, (int32)v, vcd->volt_scale, "", "V");
    else scope_print_value(measurementtext, (int32)v, vcd->volt_scale, "", "A");
}

//----------------------------------------------------------------------------------------------------------------------------------

//Remote control: the number behind the last text made by scope_print_value, before it is cut to three digits.
//The number is value * 0.01 * 1000^(scale - 4), see magnitude_scaler.
int32  print_value_last_value = 0;
uint32 print_value_last_scale = 0;

void scope_print_value(char *buffer, int32 value, uint32 scale, char *header, char *sign)
{
  uint32 negative = 0;

  print_value_last_value = value;
  print_value_last_scale = scale;
  
  //Copy the header into the string buffer
  buffer = strcpy(buffer, header);

  //Check if negative value
  if(value < 0)
  {
    //Negate if so and signal negative sign needed
    value = -value;
    negative = 1;
  }
  
  //Need to find the magnitude scale for the input
  //The calculations are based on fixed point
  while(value >= 100000)
  {
    //Skip to the next magnitude
    scale++;

    //Bring the value in range
    value /= 1000;
  }

  //Format the remainder for displaying. Only 3 digits are allowed to be displayed
  if(value < 1000)
  {
    //Less then 1000 means x.yy
    buffer = scope_print_decimal(buffer, value, 2, negative);
  }
  else if(value < 10000)
  {
    //More then 1000 but less then 10000 means xx.y
    value /= 10;
    buffer = scope_print_decimal(buffer, value, 1, negative);
  }
  else
  {
    //More then 10000 and less then 100000 means xxx
    value /= 100;
    buffer = scope_print_decimal(buffer, value, 0, negative);
  }

  //Make sure scale is not out of range
  if(scale > 7)
  {
    scale = 7;
  }

  //Add the magnitude scaler
  buffer = strcpy(buffer, magnitude_scaler[scale]);

  //Add the type of measurement sign
  strcpy(buffer, sign);
}

//----------------------------------------------------------------------------------------------------------------------------------

char *scope_print_decimal(char *buffer, int32 value, uint32 decimals, uint32 negative)
{
  char   b[12];
  uint32 i = 12;   //Start beyond the array since the index is pre decremented
  uint32 s;

  //For value 0 no need to do the work
  if(value == 0)
  {
    //Value is zero so just set 0 character
    b[--i] = '0';
  }
  else
  {
    //Process the digits
    while(value)
    {
      //Set current digit to decreased index
      b[--i] = (value % 10) + '0';

      //Check if decimal point needs to be placed
      if(i == 12 - decimals)
      {
        //If so put it in
        b[--i] = '.';
        if ((value/10) == 0) b[--i] = '0';  //if 0.xxV then 0 before .
      }

      //Take of the current digit
      value /= 10; 
    }
  }

  //Check if negative number and if so put a minus in front of it
  if(negative)
    b[--i] = '-';
  
  //Determine the size of the string
  s = 12 - i;

  //Copy to the buffer
  memcpy(buffer, &b[i], s);

  //terminate the string
  buffer[s] = 0;

  //Return the position of the terminator to allow appending
  return(&buffer[s]);
}

//----------------------------------------------------------------------------------------------------------------------------------
// File display functions
//----------------------------------------------------------------------------------------------------------------------------------
//Simplest setup here is to put all important data in a struct and make it such that a pointer is used to point to the active one
//This way no memory needs to be copied
//Needs a bit of a re write but might improve things a bit
//Depends on how the pointer setup effects the main code

void scope_save_setup(PSCOPESETTINGS settings)
{
  //For now just copy the settings to the given struct
  memcpy(settings, &scopesettings, sizeof(SCOPESETTINGS));
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_restore_setup(PSCOPESETTINGS settings)
{
  //For now just copy the settings from the given struct
  memcpy(&scopesettings, settings, sizeof(SCOPESETTINGS));
}

//----------------------------------------------------------------------------------------------------------------------------------
//These functions are for handling the settings to and from file

//v1.00z0: set by SAVE WAVE for a logger roll record (scope_roll_linearize)
uint32 roll_file_count = 0;
uint32 roll_file_view  = 0;

void scope_prepare_setup_for_file(void)
{
  uint32 *ptr = viewfilesetupdata;
  uint32 index = 0;
  uint32 channel;
  uint32 measurement;
  uint32 checksum = 0;

  //Best to clear the buffer first since not all bytes are used
  memset((uint8 *)viewfilesetupdata, 0, sizeof(viewfilesetupdata));

  //Put in a version number for the waveform view file
  ptr[1] = WAVEFORM_FILE_VERSION;
  //memcpy(&ptr[1], WAVEFORM_FILE_VERSION, 8);
  
  //Put in a firmware version for the waveform view file
  memcpy(&ptr[2], VERSION_STRING, 7);

  //v1.01k0: the record length of this capture (the file always holds SAMPLE_COUNT bytes per channel, only these are valid)
  ptr[WAV_SAMPLES_MAGIC_OFFSET] = WAV_SAMPLES_MAGIC;
  ptr[WAV_SAMPLES_COUNT_OFFSET] = fpgasettings.totalsamples;
  ptr[WAV_SAMPLES_TRIG_OFFSET]  = fpgasettings.settriggerpoint;
    
  //Leave space for file version and checksum data  21
  index = CHANNEL1_SETTING_OFFSET;
  
  //Copy the needed channel 1 settings and measurements 
  ptr[index++] = scopesettings.channel1.enable;
  ptr[index++] = scopesettings.channel1.displayvoltperdiv;
  ptr[index++] = scopesettings.channel1.samplevoltperdiv;
  ptr[index++] = scopesettings.channel1.fftenable;
  ptr[index++] = scopesettings.channel1.coupling;
  ptr[index++] = scopesettings.channel1.magnification;
  ptr[index++] = scopesettings.channel1.V_A;
  ptr[index++] = scopesettings.channel1.traceposition;
  ptr[index++] = scopesettings.channel1.min;
  ptr[index++] = scopesettings.channel1.max;
  ptr[index++] = scopesettings.channel1.average;
  ptr[index++] = scopesettings.channel1.rms;
  ptr[index++] = scopesettings.channel1.center;
  ptr[index++] = scopesettings.channel1.peakpeak;
  ptr[index++] = scopesettings.channel1.frequencyvalid;
  ptr[index++] = scopesettings.channel1.frequency;
  ptr[index++] = scopesettings.channel1.lowtime;
  ptr[index++] = scopesettings.channel1.hightime;
  ptr[index++] = scopesettings.channel1.periodtime;
  ptr[index++] = scopesettings.channel1.dcoffset;
  ptr[index++] = scopesettings.channel1.invert;

  //Leave some space for channel 2 settings changes 21
  index = CHANNEL2_SETTING_OFFSET;
  
  //Copy the needed channel 2 settings and measurements 
  ptr[index++] = scopesettings.channel2.enable;
  ptr[index++] = scopesettings.channel2.displayvoltperdiv;
  ptr[index++] = scopesettings.channel2.samplevoltperdiv;
  ptr[index++] = scopesettings.channel2.fftenable;
  ptr[index++] = scopesettings.channel2.coupling;
  ptr[index++] = scopesettings.channel2.magnification;
  ptr[index++] = scopesettings.channel2.V_A;
  ptr[index++] = scopesettings.channel2.traceposition;
  ptr[index++] = scopesettings.channel2.min;
  ptr[index++] = scopesettings.channel2.max;
  ptr[index++] = scopesettings.channel2.average;
  ptr[index++] = scopesettings.channel2.rms;
  ptr[index++] = scopesettings.channel2.center;
  ptr[index++] = scopesettings.channel2.peakpeak;
  ptr[index++] = scopesettings.channel2.frequencyvalid;
  ptr[index++] = scopesettings.channel2.frequency;
  ptr[index++] = scopesettings.channel2.lowtime;
  ptr[index++] = scopesettings.channel2.hightime;
  ptr[index++] = scopesettings.channel2.periodtime;
  ptr[index++] = scopesettings.channel2.dcoffset;
  ptr[index++] = scopesettings.channel2.invert;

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
  ptr[index++] = scopesettings.ACQ_trace;
  //v1.00z0: a logger roll record: columns and the columns right of the shown part (0 / 0 otherwise)
  ptr[index++] = roll_file_count;
  ptr[index++] = roll_file_view;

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
  
  //Calculate a checksum over the settings data
  for(index=1;index<VIEW_NUMBER_OF_SETTINGS;index++)
  {
    checksum += ptr[index];
  }
  
  //Add the sample data too
  for(index=0;index<750;index++)
  {
    //Add both the channels
    checksum += channel1tracebuffer[index];
    checksum += channel2tracebuffer[index];
  }

  //Store the checksum at the beginning of the file
  ptr[0] = checksum;
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_restore_setup_from_file(void)
{
  uint32 *ptr = viewfilesetupdata;
  uint32 index = 0;
  uint32  tmp = 0;
  uint32 channel;
  uint32 measurement;

  //Leave space for file version and checksum data  21
  index = CHANNEL1_SETTING_OFFSET;
  
  //Copy the needed channel 1 settings and measurements
  scopesettings.channel1.enable            = ptr[index++];
  scopesettings.channel1.displayvoltperdiv = ptr[index++];
  scopesettings.channel1.samplevoltperdiv  = ptr[index++];
  scopesettings.channel1.fftenable         = ptr[index++];
  scopesettings.channel1.fftenable = 0;     //v1.00z3: no FFT in the channel menu any more, never on
  scopesettings.channel1.coupling          = ptr[index++];
  scopesettings.channel1.magnification     = ptr[index++];
  scopesettings.channel1.V_A               = ptr[index++];
  scopesettings.channel1.traceposition     = ptr[index++];
  scopesettings.channel1.min               = ptr[index++];
  scopesettings.channel1.max               = ptr[index++];
  scopesettings.channel1.average           = ptr[index++];
  scopesettings.channel1.rms               = ptr[index++];
  scopesettings.channel1.center            = ptr[index++];
  scopesettings.channel1.peakpeak          = ptr[index++];
  scopesettings.channel1.frequencyvalid    = ptr[index++];
  scopesettings.channel1.frequency         = ptr[index++];
  scopesettings.channel1.lowtime           = ptr[index++];
  scopesettings.channel1.hightime          = ptr[index++];
  scopesettings.channel1.periodtime        = ptr[index++];
  scopesettings.channel1.dcoffset          = ptr[index++];
  scopesettings.channel1.invert            = ptr[index++];

  //Leave some space for channel 2 settings changes 21
  index = CHANNEL2_SETTING_OFFSET;
  
  //Copy the needed channel 2 settings and measurements
  scopesettings.channel2.enable            = ptr[index++];
  scopesettings.channel2.displayvoltperdiv = ptr[index++];
  scopesettings.channel2.samplevoltperdiv  = ptr[index++];
  scopesettings.channel2.fftenable         = ptr[index++];
  scopesettings.channel2.fftenable = 0;     //v1.00z3: no FFT in the channel menu any more, never on
  scopesettings.channel2.coupling          = ptr[index++];
  scopesettings.channel2.magnification     = ptr[index++];
  scopesettings.channel2.V_A               = ptr[index++];
  scopesettings.channel2.traceposition     = ptr[index++];
  scopesettings.channel2.min               = ptr[index++];
  scopesettings.channel2.max               = ptr[index++];
  scopesettings.channel2.average           = ptr[index++];
  scopesettings.channel2.rms               = ptr[index++];
  scopesettings.channel2.center            = ptr[index++];
  scopesettings.channel2.peakpeak          = ptr[index++];
  scopesettings.channel2.frequencyvalid    = ptr[index++];
  scopesettings.channel2.frequency         = ptr[index++];
  scopesettings.channel2.lowtime           = ptr[index++];
  scopesettings.channel2.hightime          = ptr[index++];
  scopesettings.channel2.periodtime        = ptr[index++];
  scopesettings.channel2.dcoffset          = ptr[index++];
  scopesettings.channel2.invert            = ptr[index++];
  
  //Leave some space for trigger information changes    11
  index = TRIGGER_SETTING_OFFSET;
  
  //Copy the needed scope trigger settings
  scopesettings.timeperdiv                = ptr[index++];
  scopesettings.samplerate                = ptr[index++];
  scopesettings.triggermode               = ptr[index++];
  scopesettings.triggeredge               = ptr[index++];
  scopesettings.triggerchannel            = ptr[index++];
  scopesettings.triggerlevel              = ptr[index++];
  //scopesettings.triggerhorizontalposition = ptr[index++];
  
  tmp                                     = ptr[index++];
  scopesettings.triggerhorizontalposition = tmp<<16;
  scopesettings.triggerhorizontalposition+= ptr[index++]; //int32 !!!
  
  scopesettings.triggerverticalposition   = ptr[index++];
  disp_have_trigger                       = ptr[index++];
  disp_trigger_index                      = ptr[index++];

  //Leave some space for other scope settings changes   10
  index = OTHER_SETTING_OFFSET;
  
  //Copy the needed other scope settings
  scopesettings.movespeed        = ptr[index++];
  scopesettings.rightmenustate   = ptr[index++];
  if(scopesettings.rightmenustate > 1) scopesettings.rightmenustate = 0;     //v1.01f3: the DC shift cal pages 2..4 are gone
  scopesettings.screenbrightness = ptr[index++];
  scopesettings.gridbrightness   = ptr[index++];
  scopesettings.alwaystrigger50  = ptr[index++];
  scopesettings.xymodedisplay    = ptr[index++];
  scopesettings.confirmationmode = ptr[index++];
  scopesettings.long_mode        = ptr[index++];
  scopesettings.average_mode     = ptr[index++];
  if(scopesettings.average_mode >= AVERAGE_MODES) scopesettings.average_mode = 0;   //v1.00w2
  scopesettings.ACQ_trace        = ptr[index++];
  if(scopesettings.ACQ_trace >= TRACE_MODES) scopesettings.ACQ_trace = 0;   //v1.00v8
  //v1.00z0: a logger roll record (0 in other and older files)
  {
    uint32 rc = ptr[index++];
    uint32 rv = ptr[index++];

    scope_roll_view_set(scopesettings.long_mode ? rc : 0, rv);
  }
  //scopesettings.long_memory      = 0;           //docasne zrusene

  index = CURSOR_SETTING_OFFSET;
  
  //Copy the cursor settings
  scopesettings.timecursorsenable   = ptr[index++];
  scopesettings.voltcursorsenable   = ptr[index++];
  scopesettings.timecursor1position = ptr[index++];
  scopesettings.timecursor2position = ptr[index++];
  scopesettings.voltcursor1position = ptr[index++];
  scopesettings.voltcursor2position = ptr[index++];
  scopesettings.lockcursors         = ptr[index++]; //lock move cursors
  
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
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01k0: a loaded waveform is shown, measured, decoded and exported with its own record length, not with the one set
//now (saved at 3000, set 16000: the rest of the buffer was old data). The live values are kept at the first load and
//put back by scope_wave_samples_restore (viewer closed, power off); scopesettings.samplecount / nofsamples come back
//with scope_restore_setup of the caller.

static uint8  wav_live_kept = 0;
static uint16 wav_live_total;
static uint16 wav_live_trig;

//After scope_restore_setup_from_file: filesize is the size of the open .wav file (for files of older versions)
void scope_wave_samples_apply(uint32 filesize)
{
  uint32 *ptr = viewfilesetupdata;
  uint32 n, tp;

  if(!wav_live_kept)
  {
    wav_live_total = fpgasettings.totalsamples;
    wav_live_trig  = fpgasettings.settriggerpoint;
    wav_live_kept  = 1;
  }

  if((ptr[WAV_SAMPLES_MAGIC_OFFSET] == WAV_SAMPLES_MAGIC) && (ptr[WAV_SAMPLES_COUNT_OFFSET] >= 2) &&
     (ptr[WAV_SAMPLES_COUNT_OFFSET] <= SAMPLE_COUNT))
  {
    n  = ptr[WAV_SAMPLES_COUNT_OFFSET];
    tp = ptr[WAV_SAMPLES_TRIG_OFFSET];
  }
  else
  {
    //A file of an older version: the length is not in it. As before, the record length set now, but never more than
    //the samples the file holds (files of the 3000 byte buffer)
    n  = wav_live_total;
    tp = wav_live_trig;

    if(filesize > sizeof(viewfilesetupdata))
    {
      uint32 m = (filesize - sizeof(viewfilesetupdata)) / 2;

      if(m < n)
        n = m;
    }
  }

  if(n > SAMPLE_COUNT)
    n = SAMPLE_COUNT;

  if(n < 2)
    n = 2;

  if(tp >= n)
    tp = n / 2;

  fpgasettings.totalsamples    = (uint16)n;
  fpgasettings.settriggerpoint = (uint16)tp;
  scopesettings.samplecount    = n;
  scopesettings.nofsamples     = n / 2;

  //A trigger index of the file past its record (damaged file): the middle
  if(disp_trigger_index >= n)
    disp_trigger_index = tp;
}

void scope_wave_samples_restore(void)
{
  if(!wav_live_kept)
    return;

  fpgasettings.totalsamples    = wav_live_total;
  fpgasettings.settriggerpoint = wav_live_trig;
  wav_live_kept = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------

int32 scope_check_waveform_file(void)
{
  uint32 index;
  uint32 checksum = 0;
  
  //Calculate a checksum over the settings data
  for(index=1;index<VIEW_NUMBER_OF_SETTINGS;index++)
  {
    checksum += viewfilesetupdata[index];
  }
  
  //Add the sample data too
  for(index=0;index<750;index++)
  {
    //Add both the channels
    checksum += channel1tracebuffer[index];
    checksum += channel2tracebuffer[index];
  }

  //Check if it matches the checksum in the file
  if(viewfilesetupdata[0] == checksum)
  {
    return(0);
  }
  
  //Something is wrong so signal it
  return(-1);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_print_file_name(uint32 filenumber)
{
  char    b[12];
  uint32  i = 12;   //Start beyond the array since the index is pre decremented
  uint32  s;

  //For file number 0 no need to do the work
  if(filenumber == 0)
  {
    //Value is zero so just set a 0 character
    b[--i] = '0';
  }
  else
  {
    //Process the digits
    while(filenumber)
    {
      //Set current digit to decreased index
      b[--i] = (filenumber % 10) + '0';

      //Take of the current digit
      filenumber /= 10;
    }
  }

  //Determine the size of the decimal part
  s = 12 - i;

  //Copy the path name first
  memcpy(viewfilename, (*view_path_info()).name, (*view_path_info()).length);
  
  //Copy in the decimal file number
  memcpy(&viewfilename[(*view_path_info()).length], &b[i], s);

  //Add the extension
  memcpy(&viewfilename[(*view_path_info()).length + s], view_file_extension[viewtype & VIEW_TYPE_MASK], 5);
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.00v5: each thumbnail name is "<folder><number><extension>", a 0 and the time stamp (with the RTC on). The folder part
//(up to the last backslash) is replaced with the folder of the current view type, the rest is kept
void scope_thumbnail_fix_paths(void)
{
  const PATHINFO *path = view_path_info();
  int8   tmp[sizeof(viewthumbnaildata[0].filename)];
  uint32 item, i, n, start, end, o;

  for(item=0;item<viewavailableitems;item++)
  {
    int8 *fn = viewthumbnaildata[item].filename;

    //Find the end of the name and the start of the file part
    for(i=0,start=0;(i<sizeof(tmp)) && fn[i];i++)
    {
      if(fn[i] == '\\')
        start = i + 1;
    }

    end = i;

    //Already in the right folder, or a damaged entry
    if((end >= sizeof(tmp)) || ((start == path->length) && (memcmp(fn, path->name, start) == 0)))
      continue;

    //New folder, the file part, the 0 and whatever follows it (the time stamp)
    memcpy(tmp, path->name, path->length);
    o = path->length;

    for(i=start;(i<sizeof(tmp)) && (o<sizeof(tmp));i++,o++)
      tmp[o] = fn[i];

    //Never cut the end: the last byte stays a 0
    tmp[sizeof(tmp) - 1] = 0;

    //Fill the rest with 0 when the name got shorter
    for(n=o;n<sizeof(tmp);n++)
      tmp[n] = 0;

    memcpy(fn, tmp, sizeof(tmp));
  }
}

int32 scope_load_thumbnail_file(void)
{
  int32  result;
  uint32 size;

  //v1.00v5: the scope pictures moved from \pictures\ to \pic_scope\. When only the old folder is there it is renamed,
  //the paths in its thumbnail file are corrected below
  if(viewtype == VIEW_TYPE_PICTURE)
  {
    if((f_stat("\\pic_scope", 0) == FR_NO_FILE) && (f_stat("\\pictures", 0) == FR_OK))
      f_rename("\\pictures", "\\pic_scope");
  }

  //Set the name in the global buffer for message display
  strcpy(viewfilename, (*view_path_info()).name);

  //Check the status of the directory for this view type
  result = f_stat(viewfilename, 0);

  //See if there is an error
  if(result != FR_OK)
  {
    //If so check if the directory does not exist
    if(result == FR_NO_FILE)
    {
      //Create the directory
      result = f_mkdir(viewfilename);

      if(result != FR_OK)
      {
        //Show a message stating creating the directory failed
        scope_display_file_status_message(MESSAGE_DIRECTORY_CREATE_FAILED, 0);

        //No sense to continue, so return with an error
        return(-1);
      }

      //Set the name in the global buffer for message display
      strcpy(viewfilename, view_thumbnail_name());

      //With the directory created it is also needed to create the thumbnail file
      result = f_open(&viewfp, viewfilename, FA_CREATE_ALWAYS | FA_WRITE);

      if(result != FR_OK)
      {
        //Show a message stating creating the file failed
        scope_display_file_status_message(MESSAGE_FILE_CREATE_FAILED, 0);

        //No sense to continue, so return with an error
        return(-1);
      }

      //Reset the number of available items
      viewavailableitems = 0;

      //Write the no thumbnails yet data
      result = f_write(&viewfp, &viewavailableitems, sizeof(viewavailableitems), 0);

      //Close the file
      f_close(&viewfp);

      if(result != FR_OK)
      {
        //Show a message stating writing the file failed
        scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);

        //No sense to continue, so return with an error
        return(-1);
      }

      //No items to be loaded so done
      return(0);
    }
    else
    {
      //Show a message stating the file system failed
      scope_display_file_status_message(MESSAGE_FILE_SYSTEM_FAILED, 1);

      //No sense to continue, so return with an error
      return(-1);
    }
  }

  //Clear the file number list to avoid errors when swapping between the two types
  memset(viewfilenumberdata, 0, sizeof(viewfilenumberdata));

  //Set the name in the global buffer for message display
  strcpy(viewfilename, view_thumbnail_name());

  //Try to open the thumbnail file for this view type
  result = f_open(&viewfp, viewfilename, FA_READ);

  //Check the result
  if(result == FR_OK)
  {
    //Opened ok, so read the number of items
    result = f_read(&viewfp, &viewavailableitems, sizeof(viewavailableitems), 0);

    if(result != FR_OK)
    {
      //Show a message stating reading the file failed
      scope_display_file_status_message(MESSAGE_FILE_READ_FAILED, 0);

      //Close the file
      f_close(&viewfp);

      //No sense to continue, so return with an error
      return(-1);
    }

    //Based on the number of available items load the rest of the data
    if(viewavailableitems)
    {
      //Calculate the number of bytes to read for the file number list
      size = viewavailableitems * sizeof(uint16);

      //Check if there is an error
      if(size > VIEW_FILE_NUMBER_DATA_SIZE)
      {
        //Show a message stating that the thumbnail file is corrupt
        scope_display_file_status_message(MESSAGE_THUMBNAIL_FILE_CORRUPT, 0);

        //Reset the number of available items
        viewavailableitems = 0;

        //Write the no thumbnails yet data
        result = f_write(&viewfp, &viewavailableitems, sizeof(viewavailableitems), 0);

        //Close the file
        f_close(&viewfp);

        if(result != FR_OK)
        {
          //Show a message stating writing the file failed
          scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);

          //No sense to continue, so return with an error
          return(-1);
        }

        //No items to be loaded any more so done
        return(0);
      }

      //Read the file number data
      result = f_read(&viewfp, viewfilenumberdata, size, 0);

      if(result != FR_OK)
      {
        //Show a message stating reading the file failed
        scope_display_file_status_message(MESSAGE_FILE_READ_FAILED, 0);

        //Close the file
        f_close(&viewfp);

        //No sense to continue, so return with an error
        return(-1);
      }

      //Calculate the number of bytes to read for the thumbnail data
      size = viewavailableitems * sizeof(THUMBNAILDATA);

      //Check if there is an error
      if(size > VIEW_THUMBNAIL_DATA_SIZE)
      {
        //Show a message stating that the thumbnail file is corrupt
        scope_display_file_status_message(MESSAGE_THUMBNAIL_FILE_CORRUPT, 0);

        //Reset the number of available items
        viewavailableitems = 0;

        //Write the no thumbnails yet data
        result = f_write(&viewfp, &viewavailableitems, sizeof(viewavailableitems), 0);

        //Close the file
        f_close(&viewfp);

        if(result != FR_OK)
        {
          //Show a message stating writing the file failed
          scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);

          //No sense to continue, so return with an error
          return(-1);
        }

        //No items to be loaded any more so done
        return(0);
      }

      //Read the thumbnail data
      result = f_read(&viewfp, viewthumbnaildata, size, 0);

      if(result != FR_OK)
      {
        //Show a message stating reading the file failed
        scope_display_file_status_message(MESSAGE_FILE_READ_FAILED, 0);

        //Close the file
        f_close(&viewfp);

        //No sense to continue, so return with an error
        return(-1);
      }

      //v1.00v5: the stored names carry the folder, so put the current folder of this type in front of each file name
      scope_thumbnail_fix_paths();
    }

    //Close the file
    f_close(&viewfp);
  }
  //Failure then check if file does not exist
  else if(result == FR_NO_FILE)
  {
    //Need the file so create it
    result = f_open(&viewfp, viewfilename, FA_CREATE_ALWAYS | FA_WRITE);

    //Check if file is created ok
    if(result == FR_OK)
    {
      //Reset the number of available items
      viewavailableitems = 0;

      //Write the no thumbnails yet data
      result = f_write(&viewfp, &viewavailableitems, sizeof(viewavailableitems), 0);

      //Close the file
      f_close(&viewfp);

      if(result != FR_OK)
      {
        //Show a message stating writing the file failed
        scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);

        //No sense to continue, so return with an error
        return(-1);
      }
    }
    else
    {
      //Show a message stating creating the file failed
      scope_display_file_status_message(MESSAGE_FILE_CREATE_FAILED, 0);

      //No sense to continue, so return with an error
      return(-1);
    }
  }

  //Signal all went well
  return(0);
}

//----------------------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01k3: fast file write. Without the MMU the D-cache does not work, and FatFs writes cluster by cluster with a FAT
//update and a card command for each (SAVE PICTURE ~0.9 s). Here the new (empty) file is allocated in one contiguous
//piece (f_expand, the FAT written once) and its sectors go to the card directly: every run of whole sectors that lies
//in one part (segment) of the data with one multi block command from the part itself, a sector across parts (or the
//last, partly filled one) through a 512 byte buffer. The file content is exactly the parts one after the other, so the
//formats do not change. A failed run is tried again in pieces of 128 sectors; without f_expand or when the card write
//fails the file is written with f_write as before. path: SCOPE_FW_DIRECT, _PARTS, _NOEXPAND, _FWRITE. progress (may be
//0) gets the bytes written so far after each run.

static uint32 fw_sec[128];     //512 bytes, word aligned

uint32 scope_fast_write(FIL *fp, const SCOPE_FWSEG *seg, uint32 nseg, uint32 *path, void (*progress)(uint32 done, uint32 total))
{
  FATFS  *fs;
  uint32  total = 0, nsec, s, k, off, pos, r, n, i, res = FR_OK;
  uint32  parts = 0;
  LBA_t   lba;
  UINT    w;

  for(k = 0; k < nseg; k++)
    total += seg[k].n;

  if(path)
    *path = SCOPE_FW_DIRECT;

  if(total == 0)
    return(FR_OK);

  if(f_expand(fp, total, 1) != FR_OK)
  {
    if(path)
      *path = SCOPE_FW_NOEXPAND;

    goto fallback;
  }

  fs   = fp->obj.fs;
  lba  = fs->database + ((LBA_t)fs->csize * (fp->obj.sclust - 2));
  nsec = (total + 511) / 512;

  for(s = 0; s < nsec; )
  {
    pos = s * 512;

    //The part with this sector's first byte
    for(k = 0, off = pos; (k < nseg) && (off >= seg[k].n); k++)
      off -= seg[k].n;

    if((k < nseg) && ((off + 512) <= seg[k].n))
    {
      //Whole sectors inside this part: one command (in pieces when it fails)
      r = (seg[k].n - off) / 512;

      //With a progress display at most 1 MB a command (it is called after each)
      if(progress && (r > 2048))
        r = 2048;

      if(sd_card_write(lba + s, r, (uint8 *)seg[k].p + off) != SD_OK)
      {
        parts = 1;

        for(i = 0; i < r; i += n)
        {
          n = ((r - i) > 128) ? 128 : (r - i);

          if(sd_card_write(lba + s + i, n, (uint8 *)seg[k].p + off + (i * 512)) != SD_OK)
            break;
        }

        if(i < r)
        {
          if(path)
            *path = SCOPE_FW_FWRITE;

          goto fallback;
        }
      }

      s += r;
    }
    else
    {
      //A sector across parts or the last one: through the buffer, the rest 0
      uint8 *b = (uint8 *)fw_sec;
      uint32 j = 0, c;

      while((j < 512) && (k < nseg))
      {
        c = seg[k].n - off;

        if(c > (512 - j))
          c = 512 - j;

        memcpy(&b[j], seg[k].p + off, c);
        j  += c;
        off = 0;
        k++;
      }

      if(j < 512)
        memset(&b[j], 0, 512 - j);

      if(sd_card_write(lba + s, 1, b) != SD_OK)
      {
        if(path)
          *path = SCOPE_FW_FWRITE;

        goto fallback;
      }

      s++;
    }

    if(progress)
      progress(((s * 512) < total) ? (s * 512) : total, total);
  }

  if(parts && path)
    *path = SCOPE_FW_PARTS;

  return(FR_OK);

fallback:
  //As before: f_write of the parts (over the allocated chain when f_expand worked)
  res = f_lseek(fp, 0);

  for(k = 0; (k < nseg) && (res == FR_OK); k++)
  {
    if(seg[k].n && (((res = f_write(fp, seg[k].p, seg[k].n, &w)) == FR_OK) && (w != seg[k].n)))
      res = FR_DENIED;
  }

  return(res);
}

#if 0 //v1.01k3: the same file in one contiguous piece (scope_fast_write)
int32 scope_save_thumbnail_file(void)
{
  int32  result;
  uint32 size;

  //Set the name in the global buffer for message display
  strcpy(viewfilename, view_thumbnail_name());

  //Try to open the thumbnail file for this view type
  result = f_open(&viewfp, viewfilename, FA_CREATE_ALWAYS | FA_WRITE);

  //Only if the file is opened write to it
  if(result == FR_OK)
  {
    //Write the number of available items to the file
    result = f_write(&viewfp, &viewavailableitems, sizeof(viewavailableitems), 0);

    if(result != FR_OK)
    {
      //Show a message stating writing the file failed
      scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);

      //Close the file
      f_close(&viewfp);

      //No sense to continue, so return with an error
      return(-1);
    }

    //Based on the number of available items write the rest of the data
    if(viewavailableitems)
    {
      //Calculate the number of bytes to write for the file number list
      size = viewavailableitems * sizeof(uint16);

      //Write the file number list to the file
      result = f_write(&viewfp, viewfilenumberdata, size, 0);

      if(result != FR_OK)
      {
        //Show a message stating writing the file failed
        scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);

        //Close the file
        f_close(&viewfp);

        //No sense to continue, so return with an error
        return(-1);
      }

      //Calculate the number of bytes to write for the thumbnail data
      size = viewavailableitems * sizeof(THUMBNAILDATA);

      //Write the thumbnail data to the file
      result = f_write(&viewfp, viewthumbnaildata, size, 0);

      if(result != FR_OK)
      {
        //Show a message stating writing the file failed
        scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);

        //Close the file
        f_close(&viewfp);

        //No sense to continue, so return with an error
        return(-1);
      }
    }

    //Close the file
    f_close(&viewfp);

    //v1.01i1: the names of the files with the list
    scope_names_flush();
  }
  else
  {
    //Show a message stating the file system failed
    scope_display_file_status_message(MESSAGE_FILE_SYSTEM_FAILED, 1);

    //No sense to continue, so return with an error
    return(-1);
  }

  //Signal no problem occurred
  return(0);
}
#endif
int32 scope_save_thumbnail_file(void)
{
  int32  result;

  //Set the name in the global buffer for message display
  strcpy(viewfilename, view_thumbnail_name());

  //Try to open the thumbnail file for this view type
  result = f_open(&viewfp, viewfilename, FA_CREATE_ALWAYS | FA_WRITE);

  //Only if the file is opened write to it
  if(result == FR_OK)
  {
    //v1.01k3: count, file numbers and thumbnails (as before) in one contiguous piece (scope_fast_write). The whole list is
    //written on every save: up to 1000 x 408 bytes
    SCOPE_FWSEG sg[3] = { { (const uint8 *)&viewavailableitems, sizeof(viewavailableitems) },
                          { (const uint8 *)viewfilenumberdata, viewavailableitems * sizeof(uint16) },
                          { (const uint8 *)viewthumbnaildata, viewavailableitems * sizeof(THUMBNAILDATA) } };

    result = scope_fast_write(&viewfp, sg, 3, 0, 0);

    if(result != FR_OK)
    {
      //Show a message stating writing the file failed
      scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);

      //Close the file
      f_close(&viewfp);

      //No sense to continue, so return with an error
      return(-1);
    }

    //Close the file
    f_close(&viewfp);

    //v1.01i1: the names of the files with the list
    scope_names_flush();
  }
  else
  {
    //Show a message stating the file system failed
    scope_display_file_status_message(MESSAGE_FILE_SYSTEM_FAILED, 1);

    //No sense to continue, so return with an error
    return(-1);
  }

  //Signal no problem occurred
  return(0);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_save_view_item_file(int32 type)
{
  uint32  newnumber;
  uint32  result;
  uint16 *fnptr;
  uint16 *eptr;

  //Save the current view type to be able to determine if the thumbnail file need to be reloaded
  uint32 currentviewtype = viewtype;

  //Switch to the given type
  viewtype = type;

  //Load the thumbnail file for this type. Needed for finding the file name and to add the thumbnail
  if(scope_load_thumbnail_file() != 0)
  {
    //Loading the thumbnail file failed so no sense in going on
    return;
  }

  //Check if there is still room for a new item
  if(viewavailableitems >= VIEW_MAX_ITEMS)
  {
    //Show the user there is no more room for a new item
    scope_display_file_status_message(MESSAGE_THUMBNAIL_FILE_FULL, 1);

    //No sense to continue
    return;
  }

  //Set the end pointer
  eptr = &viewfilenumberdata[viewavailableitems];

  //Find the first free file number
  //Most likely a more efficient solution for this problem exists, but this beats the original code where they try if a file number is free on the SD card with f_open
  for(newnumber=1;newnumber<VIEW_MAX_ITEMS;newnumber++)
  {
    //Start at the beginning of the list
    fnptr = viewfilenumberdata;

    //Go through the list to see if the current number is in the list
    while(fnptr < eptr)
    {
      //Check if this number is in the list
      if(*fnptr == newnumber)
      {
        //Found it, so quit the loop
        break;
      }

      //Select the next number entry
      fnptr++;
    }

    //Check if not found
    if(*fnptr != newnumber)
    {
      //Can use this number since it is not in the list
      break;
    }
  }

  //Bump all the entries in the list up
  memmove(&viewfilenumberdata[1], &viewfilenumberdata[0], viewavailableitems * sizeof(uint16));

  //Fill in the new number
  viewfilenumberdata[0] = newnumber;

  //Bump the thumbnails up to make room for the new one
  memmove(&viewthumbnaildata[1], &viewthumbnaildata[0], viewavailableitems * sizeof(THUMBNAILDATA));

  //Setup the filename for in the thumbnail
  scope_print_file_name(newnumber);
  
  //Create the thumbnail
  scope_create_thumbnail(&viewthumbnaildata[0]);

  //v1.01i1: the name of the new file (Ask for a name on SAVE) or none (an old name of a reused number goes)
  scope_name_put(type, newnumber, save_pending_label);

  //One more item in the list
  viewavailableitems++;
  
  //save the amended thumbnail file
  scope_save_thumbnail_file();

  //Copy the filename from the thumbnail filename, since the global one got written over in the saving of the thumbnail
  //Might need a re write of the message setup
  strcpy(viewfilename, viewthumbnaildata[0].filename); 
  
  //Open the new file. On failure signal this and quit
  result = f_open(&viewfp, viewfilename, FA_CREATE_ALWAYS | FA_WRITE);

  //Check if file created without problems
  if(result == FR_OK)
  {
    //For pictures the bitmap header and the screen data needs to be written
    if(VIEW_TYPE_IS_PICTURE(type))
    {     
#if 0 //v1.01i1: the tag with the name of the file (scope_draw_file_tag)
      if(tag_in_BMP)
      {
        //Set black color for background
        display_set_fg_color(BLACK_COLOR);

        //Display the file name
        PTHUMBNAILDATA thumbnaildata;
        thumbnaildata = &viewthumbnaildata[0];//0 viewcurrentindex

        if(onoffRTC) //if RTCon view rtc info
          {
            decodethumbnailfilename(thumbnaildata->filename);
            //Clear the text area
            display_fill_rect(488, 70, 210, 15);//555 140
            //Display the file name
            //Use white text and font_0
            display_set_fg_color(WHITE_COLOR);
            display_set_font(&font_0);
            display_text(488, 70, filenameRTC);
          }
          else 
          {
            //Clear the text area
            display_fill_rect(555, 70, 140, 15);//555 140
            //Display the file name
            //Use white text and font_0
            display_set_fg_color(WHITE_COLOR);
            display_set_font(&font_0);
            display_text(555, 70, thumbnaildata->filename);
          }
      }
#endif
#if 0 //v1.01k4: into the copy of the screen when SAVE PICTURE made one (scope_shot_take)
      //v1.01i1: the tag: the name of the file (or its number) and the time stamp, right aligned
      if(tag_in_BMP)
        scope_draw_file_tag(&viewthumbnaildata[0], type);
#endif
      //v1.01k4: the tag into the picture: the copy of the screen (the Saving window is on the screen, not in the copy)
      if(tag_in_BMP)
      {
        uint16 *sb = displaydata.screenbuffer;

        if(save_picture_source)
          display_set_screen_buffer(save_picture_source);

        scope_draw_file_tag(&viewthumbnaildata[0], type);
        display_set_screen_buffer(sb);
      }
      
#if 0 //v1.01k3: one contiguous file, the sectors straight to the card (scope_fast_write); same 70 byte header and pixels
      //Write the bitmap header
      result = f_write(&viewfp, bmpheader, sizeof(bmpheader), 0);

      //Check if still ok to proceed
      if(result == FR_OK)
      {
        //Write the pixel data
        result = f_write(&viewfp, (uint8 *)maindisplaybuffer, PICTURE_DATA_SIZE, 0);
      }
#endif
      //v1.01k3: the header (70 bytes, the viewer compares it) and the pixels from offset 70 as before
      {
#if 0 //v1.01k4: from the copy when there is one
        SCOPE_FWSEG sg[2] = { { bmpheader, sizeof(bmpheader) }, { (const uint8 *)maindisplaybuffer, PICTURE_DATA_SIZE } };
#endif
        SCOPE_FWSEG sg[2] = { { bmpheader, sizeof(bmpheader) },
                              { save_picture_source ? (const uint8 *)save_picture_source : (const uint8 *)maindisplaybuffer, PICTURE_DATA_SIZE } };     //v1.01k4

        result = scope_fast_write(&viewfp, sg, 2, 0, 0);
      }
    }
    //For pictures the bitmap header and the screen data needs to be written
    else if(type == VIEW_TYPE_WAVEFORM)
    {
      //v1.00z0: a logger roll record in file order (oldest column first), its length and the shown part in the setup
      scope_roll_linearize(&roll_file_count, &roll_file_view);

      //For the waveform the setup and the waveform data needs to be written
      //Save the settings for the trace portion of the data and write them to the file
      scope_prepare_setup_for_file();

      //(v1.00z1: kept for the CSV, cleared after it)
      //roll_file_count = 0;
      //roll_file_view  = 0;

#if 0 //v1.01k3: one contiguous file, the sectors straight to the card (scope_fast_write); the same bytes
      //Write the setup data to the file
      if((result = f_write(&viewfp, viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
      {
        //Write the trace data to the file
        //Save the channel 1 raw sample data
        if((result = f_write(&viewfp, (uint8 *)channel1tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)//3000
        {
          //Save the channel 2 raw sample data
          result = f_write(&viewfp, (uint8 *)channel2tracebuffer, SAMPLE_COUNT, 0);//3000
        }
      }
#endif
      //v1.01k3: setup, CH1 and CH2 samples as before, in one go
      {
        SCOPE_FWSEG sg[3] = { { (const uint8 *)viewfilesetupdata, sizeof(viewfilesetupdata) },
                              { (const uint8 *)channel1tracebuffer, SAMPLE_COUNT },
                              { (const uint8 *)channel2tracebuffer, SAMPLE_COUNT } };

        result = scope_fast_write(&viewfp, sg, 3, 0, 0);
      }
    }
    //v1.00v3: a frequency response (the sweep table) or a spectrum (the shown spectra), each its own file type
    else if(type == VIEW_TYPE_BODE)
    {
      result = bode_file_write(&viewfp);
    }
    else if(type == VIEW_TYPE_SPECTRUM)
    {
      result = spectrum_file_write(&viewfp);
    }

    //Close the file
    f_close(&viewfp);

    //v1.01i1: the name into the file too
    if(result == FR_OK)
      scope_save_name_to_file(type, newnumber);

    //v1.01i1: d) a named file's CSV is "17_<name>.csv"
    {
      static char csvname[80];

      csv_name_override = 0;

      if(save_pending_label[0])
      {
        uint32 l = 0;

        while(viewfilename[l] && (viewfilename[l] != '.'))
          l++;

        memcpy(csvname, viewfilename, l);
        csvname[l] = 0;
        my_strcat(csvname, "_");
        scope_export_file_part(&csvname[l + 1], save_pending_label);
        my_strcat(csvname, ".csv");
        csv_name_override = csvname;
      }
    }

    //v1.00v3: the CSV next to it (same name, .csv), when switched on for this type in Settings > Files & USB
    if(result == FR_OK)
    {
      if((type == VIEW_TYPE_WAVEFORM) && (scopesettings.csvexport & CSV_EXPORT_SCOPE))
        result = scope_csv_write_waveform();
      else if((type == VIEW_TYPE_BODE) && (scopesettings.csvexport & CSV_EXPORT_BODE))
        result = bode_csv_write();
      else if((type == VIEW_TYPE_SPECTRUM) && (scopesettings.csvexport & CSV_EXPORT_SPECTRUM))
        result = spectrum_csv_write();
    }

    //v1.00z1: the logger roll record values were for this file (setup and CSV)
    roll_file_count = 0;
    roll_file_view  = 0;

    //v1.01i1: the name was for this file
    csv_name_override     = 0;
    save_pending_label[0] = 0;

    //Check if all went well
    if(result == FR_OK)
    {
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

  //When a picture is saved while viewing a waveform, reload the waveform lists
  if(VIEW_TYPE_IS_PICTURE(type) && (currentviewtype != (uint32)type) && (scopesettings.waveviewmode))
  {
    //Restore the previous view type
    viewtype = currentviewtype;

    //Load the thumbnail file
    scope_load_thumbnail_file();
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

#if 0 //v1.01f9: replaced by usb_screenshot_save / usb_screenshot_service (own folder \picture, no tag, no thumbnails,
      //the screen copied in the USB interrupt)
//Ulozi aktualny obraz z obrazovky ako BMP (rovnako ako scope_save_view_item_file pre obrazkovy typ)
//Vracia 0 ak vsetko prebehlo v poriadku, inak -1
int32 take_foto(void)
{
  uint32  newnumber;
  uint32  result;
  uint16 *fnptr;
  uint16 *eptr;
  int32   status = -1;

  //Typ pohladu pre obrazok (bode / spectrum / normalny obrazok)
  int32 type = scope_picture_view_type();

  //Save the current view type to be able to determine if the thumbnail file need to be reloaded
  uint32 currentviewtype = viewtype;

  //Switch to the picture type
  viewtype = type;

  //Load the thumbnail file for this type. Needed for finding the file name and to add the thumbnail
  if(scope_load_thumbnail_file() != 0)
  {
    //Loading the thumbnail file failed so no sense in going on
    return(-1);
  }

  //Check if there is still room for a new item
  if(viewavailableitems >= VIEW_MAX_ITEMS)
  {
    //Show the user there is no more room for a new item
    scope_display_file_status_message(MESSAGE_THUMBNAIL_FILE_FULL, 1);

    return(-1);
  }

  //Set the end pointer
  eptr = &viewfilenumberdata[viewavailableitems];

  //Find the first free file number
  for(newnumber=1;newnumber<VIEW_MAX_ITEMS;newnumber++)
  {
    //Start at the beginning of the list
    fnptr = viewfilenumberdata;

    //Go through the list to see if the current number is in the list
    while(fnptr < eptr)
    {
      if(*fnptr == newnumber)
      {
        //Found it, so quit the loop
        break;
      }

      fnptr++;
    }

    //Check if not found
    if(fnptr == eptr)
    {
      //Can use this number since it is not in the list
      break;
    }
  }

  //Bump all the entries in the list up
  memmove(&viewfilenumberdata[1], &viewfilenumberdata[0], viewavailableitems * sizeof(uint16));

  //Fill in the new number
  viewfilenumberdata[0] = newnumber;

  //Bump the thumbnails up to make room for the new one
  memmove(&viewthumbnaildata[1], &viewthumbnaildata[0], viewavailableitems * sizeof(THUMBNAILDATA));

  //Setup the filename for in the thumbnail
  scope_print_file_name(newnumber);

  //Create the thumbnail (nahlad sa vytvori z aktualnej obrazovky)
  scope_create_thumbnail(&viewthumbnaildata[0]);

  //One more item in the list
  viewavailableitems++;

  //Save the amended thumbnail file
  scope_save_thumbnail_file();

  //Copy the filename from the thumbnail filename, since the global one got written over in the saving of the thumbnail
  strcpy(viewfilename, viewthumbnaildata[0].filename);

  //Open the new file
  result = f_open(&viewfp, viewfilename, FA_CREATE_ALWAYS | FA_WRITE);

  if(result == FR_OK)
  {
    //Volitelne: vypis nazvu suboru priamo do obrazu (rovnako ako povodna funkcia)
    if(tag_in_BMP)
    {
      PTHUMBNAILDATA thumbnaildata = &viewthumbnaildata[0];

      //Set black color for background
      display_set_fg_color(BLACK_COLOR);

      if(onoffRTC)
      {
        decodethumbnailfilename(thumbnaildata->filename);
        display_fill_rect(488, 70, 210, 15);
        display_set_fg_color(WHITE_COLOR);
        display_set_font(&font_0);
        display_text(488, 70, filenameRTC);
      }
      else
      {
        display_fill_rect(555, 70, 140, 15);
        display_set_fg_color(WHITE_COLOR);
        display_set_font(&font_0);
        display_text(555, 70, thumbnaildata->filename);
      }
    }

    //Write the bitmap header
    result = f_write(&viewfp, bmpheader, sizeof(bmpheader), 0);

    //Write the pixel data (aktualny obsah obrazovky)
    if(result == FR_OK)
    {
      result = f_write(&viewfp, (uint8 *)maindisplaybuffer, PICTURE_DATA_SIZE, 0);
    }

    //Close the file
    f_close(&viewfp);

    if(result == FR_OK)
    {
      scope_display_file_status_message(MESSAGE_SAVE_SUCCESSFUL, 0);
      status = 0;
    }
    else
    {
      scope_display_file_status_message(MESSAGE_FILE_WRITE_FAILED, 0);
    }
  }
  else
  {
    //Signal unable to create the file
    scope_display_file_status_message(MESSAGE_FILE_CREATE_FAILED, 0);
  }

  //When a picture is saved while viewing a waveform, reload the waveform lists
  if((currentviewtype != (uint32)type) && (scopesettings.waveviewmode))
  {
    //Restore the previous view type
    viewtype = currentviewtype;

    //Load the thumbnail file
    scope_load_thumbnail_file();
  }

  return(status);
}

//Pozadavka z USB ('p'). Nastavuje sa v preruseni, vybavuje sa v hlavnej slucke
volatile uint32 take_foto_request = 0;

//Volaj z hlavnej slucky (NIE z prerusenia). Ak bola ziadost, odfoti obrazovku
void take_foto_service(void)
{
  if(take_foto_request)
  {
    //Najprv zrusit ziadost, aby sa foto neopakovalo
    take_foto_request = 0;

    take_foto();
  }
}
#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01f9: screen picture on the USB serial command "p".
//The USB interrupt (cdc_class.c, usb_CDC_out_ep_callback) copies the screen at once into usb_shot_buffer
//(usb_screenshot_capture_irq, a few ms), so the picture is what was on the screen at the command, also with any menu
//open. The file is written later outside the interrupt by usb_screenshot_service(), called from the main loop
//(usb_CDC_service) and from tp_i2c_read_status() (all menu loops). Files: \picture\NNNN.bmp, with the clock on
//\picture\NNNN_YYYY-MM-DD_HH-MM-SS.bmp, NNNN = highest number in the folder + 1. Nothing is drawn into the picture
//(also not with "Add tag to bmp") and no thumbnails are written (not in the scope's picture browser).

#if 0 //v1.01k2: the copy behind a 72 byte BMP header in one buffer (usb_shot_file)
static uint32 usb_shot_buffer[PICTURE_DATA_SIZE / 4];
#endif
//v1.01k2: BMP header (72 bytes) + the screen copy + the rest of the last sector, word aligned: written as whole sectors
#define SHOT_HDR       72
#define SHOT_SECTORS   ((SHOT_HDR + PICTURE_DATA_SIZE + 511) / 512)
static uint32 usb_shot_file[(SHOT_SECTORS * 512) / 4];
#define SHOT_PIXELS    ((uint16 *)&usb_shot_file[SHOT_HDR / 4])

//v1.01k4: SAVE PICTURE takes the screen into this buffer first (the Saving window can then open at once and is not in
//the picture), the tag and the BMP come from the copy. A waiting "p" copy is written before; "p" meanwhile gets #BUSY.
uint16 *save_picture_source = 0;

void scope_shot_take(void)
{
  //A "p" copy that is not written yet goes first
  if(usb_screenshot_request)
    usb_screenshot_service();

  save_picture_source = SHOT_PIXELS;
  memcpy(save_picture_source, maindisplaybuffer, PICTURE_DATA_SIZE);
}

void scope_shot_release(void)
{
  save_picture_source = 0;
}

volatile uint32 usb_screenshot_request    = 0;   //1 = a copy is waiting to be written
volatile uint32 usb_screenshot_busy_reply = 0;   //1 = a "p" came while the previous copy was not written yet
static   uint32 usb_screenshot_writing    = 0;   //against a second call while writing (messages wait for touch)

//Called in the USB interrupt
void usb_screenshot_capture_irq(void)
{
  //v1.01k4: the buffer holds the SAVE PICTURE copy now: "p" gets #BUSY
  if(usb_screenshot_request || save_picture_source)
  {
    usb_screenshot_busy_reply = 1;
    return;
  }

#if 0 //v1.01k2
  memcpy(usb_shot_buffer, maindisplaybuffer, PICTURE_DATA_SIZE);
#endif
  memcpy(SHOT_PIXELS, maindisplaybuffer, PICTURE_DATA_SIZE);     //v1.01k2: behind the BMP header (word aligned)

  usb_screenshot_request = 1;
}

//Decimal number with at least 'digits' digits into dst, returns the end
static char *shot_put_num(char *dst, uint32 value, uint32 digits)
{
  char   tmp[12];
  uint32 n = 0;

  do
  {
    tmp[n++] = '0' + (value % 10);
    value /= 10;
  } while(value && (n < sizeof(tmp)));

  while(n < digits)
    tmp[n++] = '0';

  while(n)
    *dst++ = tmp[--n];

  *dst = 0;

  return(dst);
}

static uint32 shot_bcd(uint8 b)
{
  return(((b >> 4) * 10) + (b & 0x0F));
}

#if 0 //v1.01k2: replaced by shot_save_files (k1: usb_screenshot_save_files)
//Write the copied screen as \picture\<name>.bmp. name gets the file name (without folder). 0 when written.
int32 usb_screenshot_save(char *name)
{
  FIL     fp;
  DIR     dir;
  FILINFO fno;
  char    path[64];
  char   *p;
  uint32  max = 0;
  uint32  n, k;
  UINT    done;
  int32   result = -1;

  name[0] = 0;

  //Own folder, made when not there
  f_mkdir("\\picture");

  //Next number: highest leading number of the files in the folder + 1
  if(f_opendir(&dir, "\\picture") == FR_OK)
  {
    while((f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
    {
      for(k = 0, n = 0; (fno.fname[k] >= '0') && (fno.fname[k] <= '9') && (k < 9); k++)
        n = (n * 10) + (fno.fname[k] - '0');

      if(k && (n > max))
        max = n;
    }

    f_closedir(&dir);
  }

  //Name: number, with the clock on the date and time
  p = shot_put_num(name, max + 1, 4);

  if(onoffRTC)
  {
    uint8 r[7];

    rtc_read_regs(r);

    *p++ = '_';
    p = shot_put_num(p, 2000 + shot_bcd(r[6]), 4);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[5] & 0x1F), 2);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[4] & 0x3F), 2);
    *p++ = '_';
    p = shot_put_num(p, shot_bcd(r[2] & 0x3F), 2);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[1] & 0x7F), 2);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[0] & 0x7F), 2);
  }

  *p++ = '.';
  *p++ = 'b';
  *p++ = 'm';
  *p++ = 'p';
  *p   = 0;

  my_strcpy(path, "\\picture\\");
  my_strcat(path, name);

  if(f_open(&fp, path, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK)
  {
    if((f_write(&fp, bmpheader, PICTURE_HEADER_SIZE, &done) == FR_OK) && (done == PICTURE_HEADER_SIZE) &&
       (f_write(&fp, usb_shot_buffer, PICTURE_DATA_SIZE, &done) == FR_OK) && (done == PICTURE_DATA_SIZE))
    {
      result = 0;
    }

    if(f_close(&fp) != FR_OK)
      result = -1;
  }

  return(result);
}

#endif

#if 0 //v1.01k1: BMP, PNG or both with the time of each file (usb_screenshot_save_files below)
//Write a waiting copy and answer the PC. Not in an interrupt.
void usb_screenshot_service(void)
{
  char name[40];

  //A "p" while the last copy was still waiting
  if(usb_screenshot_busy_reply && !usb_screenshot_writing)
  {
    usb_screenshot_busy_reply = 0;
    usb_CDC_send_text("#BUSY\n#END\n");
    usb_CDC_in_ep_callback();
  }

  if(!usb_screenshot_request || usb_screenshot_writing)
    return;

  usb_screenshot_writing = 1;

  if(usb_screenshot_save(name) == 0)
  {
    usb_CDC_send_text("#FOTO\n#FILE ");
    usb_CDC_send_text(name);
    usb_CDC_send_text("\n#END\n");
  }
  else
  {
    usb_CDC_send_text("#ERR\n#END\n");
  }

  usb_CDC_in_ep_callback();

  //Free for the next copy
  usb_screenshot_request = 0;
  usb_screenshot_writing = 0;
}
#endif

#if 0 //v1.01k2: the k1 coder (LZ77 hash, 2 s without D-cache) and its service, replaced below
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01k1: the USB photo ("p") as BMP, PNG or both (Settings > Files & USB > USB "USB photo (p)", usb_photo_format:
//0 BMP, 1 PNG, 2 BMP + PNG, sector 709 word 167). Both files of one photo have the same number. The PNG (24 bit RGB,
//800 x 480) is encoded here in the main loop from the copy of the interrupt: zlib stream with one deflate block of the
//fixed Huffman codes, LZ77 with a hash of 3 bytes (one candidate per hash, the fast level), CRC32 of the chunks,
//Adler32 of the raw rows. No library. The time of each file goes to the console (#TIME).

#define PZ_ROW       (1 + (800 * 3))     //filter byte (0 = none) + RGB of a row
#define PZ_BUF       65536               //window buffer: the 32 KB history plus the rows to code
#define PZ_DIST_MAX  32768
#define PZ_HBITS     15
#define PZ_OUT       16384               //an IDAT chunk

static uint8  pz_win[PZ_BUF];
static int32  pz_head[1 << PZ_HBITS];    //absolute stream position + 1 of the last 3 bytes with this hash (0 none)
static uint8  pz_out[PZ_OUT + 16];
static uint32 pz_crc_table[256];
static uint16 pz_lit_code[288];          //fixed Huffman codes, bit reversed (deflate sends them MSB first)
static uint8  pz_lit_len[288];
static uint8  pz_dist_code[30];
static uint8  pz_ready = 0;

static FIL   *pz_fp;
static uint32 pz_outn, pz_bitbuf, pz_bitcnt, pz_ad_a, pz_ad_b;
static uint32 pz_base, pz_fill, pz_pos;  //pz_win holds the stream bytes pz_base .. pz_base + pz_fill - 1, next to code: pz_pos
static int32  pz_err;

static const uint16 pz_len_base[29]  = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99,
                                         115, 131, 163, 195, 227, 258 };
static const uint8  pz_len_extra[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };
static const uint16 pz_dist_base[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025,
                                         1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577 };
static const uint8  pz_dist_extra[30]= { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12,
                                         13, 13 };

static uint32 pz_reverse(uint32 code, uint32 len)
{
  uint32 r = 0;

  while(len--)
  {
    r = (r << 1) | (code & 1);
    code >>= 1;
  }

  return(r);
}

static void pz_init_tables(void)
{
  uint32 i, k, c;

  if(pz_ready)
    return;

  for(i = 0; i < 256; i++)
  {
    c = i;

    for(k = 0; k < 8; k++)
      c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);

    pz_crc_table[i] = c;
  }

  for(i = 0; i < 288; i++)
  {
    if(i < 144)      { c = 0x30 + i;          k = 8; }
    else if(i < 256) { c = 0x190 + (i - 144); k = 9; }
    else if(i < 280) { c = i - 256;           k = 7; }
    else             { c = 0xC0 + (i - 280);  k = 8; }

    pz_lit_code[i] = (uint16)pz_reverse(c, k);
    pz_lit_len[i]  = (uint8)k;
  }

  for(i = 0; i < 30; i++)
    pz_dist_code[i] = (uint8)pz_reverse(i, 5);

  pz_ready = 1;
}

static uint32 pz_crc(uint32 crc, const uint8 *d, uint32 n)
{
  while(n--)
    crc = pz_crc_table[(crc ^ *d++) & 0xFF] ^ (crc >> 8);

  return(crc);
}

static void pz_be32(uint8 *d, uint32 v)
{
  d[0] = (uint8)(v >> 24);
  d[1] = (uint8)(v >> 16);
  d[2] = (uint8)(v >> 8);
  d[3] = (uint8)v;
}

//A whole chunk: length, type, data, CRC of type and data
static void pz_chunk(const char *type, const uint8 *data, uint32 n)
{
  uint8 h[8], c[4];
  uint32 crc;
  UINT done;

  if(pz_err)
    return;

  pz_be32(h, n);
  memcpy(&h[4], type, 4);
  crc = pz_crc(0xFFFFFFFF, &h[4], 4);
  crc = pz_crc(crc, data, n) ^ 0xFFFFFFFF;
  pz_be32(c, crc);

  if((f_write(pz_fp, h, 8, &done) != FR_OK) || (done != 8) ||
     (n && ((f_write(pz_fp, data, n, &done) != FR_OK) || (done != n))) ||
     (f_write(pz_fp, c, 4, &done) != FR_OK) || (done != 4))
    pz_err = 1;
}

static void pz_flush_out(void)
{
  if(pz_outn)
    pz_chunk("IDAT", pz_out, pz_outn);

  pz_outn = 0;
}

//n bits of v, LSB first (n <= 16)
static void pz_bits(uint32 v, uint32 n)
{
  pz_bitbuf |= v << pz_bitcnt;
  pz_bitcnt += n;

  while(pz_bitcnt >= 8)
  {
    pz_out[pz_outn++] = (uint8)pz_bitbuf;
    pz_bitbuf >>= 8;
    pz_bitcnt -= 8;

    if(pz_outn >= PZ_OUT)
      pz_flush_out();
  }
}

static void pz_literal(uint32 v)
{
  pz_bits(pz_lit_code[v], pz_lit_len[v]);
}

static void pz_match(uint32 len, uint32 dist)
{
  int32 i;

  for(i = 28; (i > 0) && (pz_len_base[i] > len); i--)
    ;

  pz_literal(257 + i);

  if(pz_len_extra[i])
    pz_bits(len - pz_len_base[i], pz_len_extra[i]);

  for(i = 29; (i > 0) && (pz_dist_base[i] > dist); i--)
    ;

  pz_bits(pz_dist_code[i], 5);

  if(pz_dist_extra[i])
    pz_bits(dist - pz_dist_base[i], pz_dist_extra[i]);
}

static inline uint32 pz_hash(const uint8 *p)
{
  return(((p[0] << 10) ^ (p[1] << 5) ^ p[2]) & ((1 << PZ_HBITS) - 1));
}

//Code the window up to its end (final) or up to the last 258 bytes (more rows follow)
static void pz_compress(uint32 final)
{
  uint32 avail, best, dist, k, h, max, l;
  int32  cand, apos;
  uint8 *p, *c;

  while(pz_pos < pz_fill)
  {
    avail = pz_fill - pz_pos;

    if(!final && (avail < 258))
      break;

    best = 0;
    dist = 0;
    apos = (int32)(pz_base + pz_pos);

    if(avail >= 3)
    {
      p    = &pz_win[pz_pos];
      h    = pz_hash(p);
      cand = pz_head[h] - 1;
      pz_head[h] = apos + 1;

      if((cand >= (int32)pz_base) && (cand < apos) && ((apos - cand) <= PZ_DIST_MAX))
      {
        c   = &pz_win[cand - (int32)pz_base];
        max = (avail < 258) ? avail : 258;

        for(l = 0; (l < max) && (c[l] == p[l]); l++)
          ;

        if(l >= 3)
        {
          best = l;
          dist = (uint32)(apos - cand);
        }
      }
    }

    if(best)
    {
      pz_match(best, dist);

      //The positions inside the match into the hash too
      for(k = 1; k < best; k++)
      {
        if((pz_pos + k + 2) < pz_fill)
          pz_head[pz_hash(&pz_win[pz_pos + k])] = apos + k + 1;
      }

      pz_pos += best;
    }
    else
    {
      pz_literal(pz_win[pz_pos]);
      pz_pos++;
    }
  }
}

//A raw row into the window (Adler32 over it), older bytes than 32 KB before the coding point leave the window
static void pz_append(const uint8 *d, uint32 n)
{
  uint32 i, shift;

  for(i = 0; i < n; i++)
  {
    pz_ad_a += d[i];
    pz_ad_b += pz_ad_a;
  }

  pz_ad_a %= 65521;
  pz_ad_b %= 65521;

  if((pz_fill + n) > PZ_BUF)
  {
    shift = (pz_pos > PZ_DIST_MAX) ? (pz_pos - PZ_DIST_MAX) : 0;

    memmove(pz_win, &pz_win[shift], pz_fill - shift);
    pz_base += shift;
    pz_fill -= shift;
    pz_pos  -= shift;
  }

  memcpy(&pz_win[pz_fill], d, n);
  pz_fill += n;
}

//The copied screen (RGB565, top row first) as a PNG file. 0 when written.
static int32 usb_screenshot_write_png(const char *path)
{
  static const uint8 sig[8] = { 0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A };
  static uint8 row[PZ_ROW];
  uint8  ihdr[13];
  FIL    fp;
  UINT   done;
  uint32 x, y, v, r;
  const uint16 *src = (const uint16 *)usb_shot_buffer;
  int32  result = -1;

  pz_init_tables();

  if(f_open(&fp, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
    return(-1);

  pz_fp     = &fp;
  pz_err    = 0;
  pz_outn   = 0;
  pz_bitbuf = 0;
  pz_bitcnt = 0;
  pz_ad_a   = 1;
  pz_ad_b   = 0;
  pz_base   = 0;
  pz_fill   = 0;
  pz_pos    = 0;
  memset(pz_head, 0, sizeof(pz_head));

  if((f_write(&fp, sig, 8, &done) != FR_OK) || (done != 8))
    pz_err = 1;

  pz_be32(&ihdr[0], 800);
  pz_be32(&ihdr[4], 480);
  ihdr[8]  = 8;     //bits per channel
  ihdr[9]  = 2;     //RGB
  ihdr[10] = 0;     //deflate
  ihdr[11] = 0;     //adaptive filters (each row: 0 = none)
  ihdr[12] = 0;     //no interlace
  pz_chunk("IHDR", ihdr, 13);

  //zlib header (deflate, 32 KB window, fastest) and one final block of the fixed codes
  pz_bits(0x78, 8);
  pz_bits(0x01, 8);
  pz_bits(1, 1);
  pz_bits(1, 2);

  for(y = 0; (y < 480) && !pz_err; y++)
  {
    row[0] = 0;

    for(x = 0, r = 1; x < 800; x++)
    {
      v = src[(y * 800) + x];

      row[r++] = (uint8)(((v >> 8) & 0xF8) | (v >> 13));          //R 5 -> 8
      row[r++] = (uint8)(((v >> 3) & 0xFC) | ((v >> 9) & 0x03));   //G 6 -> 8
      row[r++] = (uint8)(((v << 3) & 0xF8) | ((v >> 2) & 0x07));   //B 5 -> 8
    }

    pz_append(row, PZ_ROW);
    pz_compress(0);
  }

  pz_compress(1);
  pz_literal(256);

  //To a byte, then Adler32 (big endian)
  if(pz_bitcnt)
    pz_bits(0, 8 - pz_bitcnt);

  v = (pz_ad_b << 16) | pz_ad_a;
  pz_bits((v >> 24) & 0xFF, 8);
  pz_bits((v >> 16) & 0xFF, 8);
  pz_bits((v >> 8) & 0xFF, 8);
  pz_bits(v & 0xFF, 8);

  pz_flush_out();
  pz_chunk("IEND", 0, 0);

  if(!pz_err)
    result = 0;

  if(f_close(&fp) != FR_OK)
    result = -1;

  return(result);
}

//v1.01k1: the photo as BMP, PNG or both. base gets the name without extension, done bit 0 BMP written, bit 1 PNG written,
//ms[0] / ms[1] the time of each file. 0 when all asked files were written.
static int32 usb_screenshot_save_files(char *base, uint32 *done, uint32 *ms)
{
  FIL     fp;
  DIR     dir;
  FILINFO fno;
  char    path[64];
  char   *p;
  uint32  max = 0;
  uint32  n, k, t0;
  UINT    w;
  int32   result = 0;
  uint32  fmt = (usb_photo_format <= 2) ? usb_photo_format : 0;

  base[0] = 0;
  *done   = 0;
  ms[0]   = 0;
  ms[1]   = 0;

  //Own folder, made when not there
  f_mkdir("\\picture");

  //Next number: highest leading number of the files in the folder + 1 (BMP and PNG count together)
  if(f_opendir(&dir, "\\picture") == FR_OK)
  {
    while((f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
    {
      for(k = 0, n = 0; (fno.fname[k] >= '0') && (fno.fname[k] <= '9') && (k < 9); k++)
        n = (n * 10) + (fno.fname[k] - '0');

      if(k && (n > max))
        max = n;
    }

    f_closedir(&dir);
  }

  //Name: number, with the clock on the date and time
  p = shot_put_num(base, max + 1, 4);

  if(onoffRTC)
  {
    uint8 r[7];

    rtc_read_regs(r);

    *p++ = '_';
    p = shot_put_num(p, 2000 + shot_bcd(r[6]), 4);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[5] & 0x1F), 2);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[4] & 0x3F), 2);
    *p++ = '_';
    p = shot_put_num(p, shot_bcd(r[2] & 0x3F), 2);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[1] & 0x7F), 2);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[0] & 0x7F), 2);
  }

  *p = 0;

  //BMP
  if(fmt != 1)
  {
    int32 ok = -1;

    t0 = timer0_get_ticks();

    my_strcpy(path, "\\picture\\");
    my_strcat(path, base);
    my_strcat(path, ".bmp");

    if(f_open(&fp, path, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK)
    {
      if((f_write(&fp, bmpheader, PICTURE_HEADER_SIZE, &w) == FR_OK) && (w == PICTURE_HEADER_SIZE) &&
         (f_write(&fp, usb_shot_buffer, PICTURE_DATA_SIZE, &w) == FR_OK) && (w == PICTURE_DATA_SIZE))
        ok = 0;

      if(f_close(&fp) != FR_OK)
        ok = -1;
    }

    ms[0] = timer0_get_ticks() - t0;

    if(ok == 0)
      *done |= 1;
    else
      result = -1;
  }

  //PNG
  if(fmt != 0)
  {
    t0 = timer0_get_ticks();

    my_strcpy(path, "\\picture\\");
    my_strcat(path, base);
    my_strcat(path, ".png");

    if(usb_screenshot_write_png(path) == 0)
      *done |= 2;
    else
    {
      f_unlink(path);
      result = -1;
    }

    ms[1] = timer0_get_ticks() - t0;
  }

  return(result);
}

//Write a waiting copy and answer the PC. Not in an interrupt.
void usb_screenshot_service(void)
{
  char   base[40], num[12];
  uint32 done, ms[2];
  int32  r;

  //A "p" while the last copy was still waiting
  if(usb_screenshot_busy_reply && !usb_screenshot_writing)
  {
    usb_screenshot_busy_reply = 0;
    usb_CDC_send_text("#BUSY\n#END\n");
    usb_CDC_in_ep_callback();
  }

  if(!usb_screenshot_request || usb_screenshot_writing)
    return;

  usb_screenshot_writing = 1;

  r = usb_screenshot_save_files(base, &done, ms);

  //#FOTO, a #FILE line per written file with its time (#TIME BMP / PNG n ms), #ERR when an asked file failed
  if(done)
    usb_CDC_send_text("#FOTO\n");

  if(done & 1)
  {
    usb_CDC_send_text("#FILE ");
    usb_CDC_send_text(base);
    usb_CDC_send_text(".bmp\n#TIME BMP ");
    shot_put_num(num, ms[0], 1);
    usb_CDC_send_text(num);
    usb_CDC_send_text(" ms\n");
  }

  if(done & 2)
  {
    usb_CDC_send_text("#FILE ");
    usb_CDC_send_text(base);
    usb_CDC_send_text(".png\n#TIME PNG ");
    shot_put_num(num, ms[1], 1);
    usb_CDC_send_text(num);
    usb_CDC_send_text(" ms\n");
  }

  if(r != 0)
    usb_CDC_send_text("#ERR\n");

  usb_CDC_send_text("#END\n");
  usb_CDC_in_ep_callback();

  //Free for the next copy
  usb_screenshot_request = 0;
  usb_screenshot_writing = 0;
}
#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01k2: faster USB photo. The scope runs without the MMU, so the D-cache does not work and every data access costs about
//90 CPU cycles: the k1 coder (LZ77 hash over 1.15 MB of RGB bytes, about 11 accesses a byte) took 2 s. Now:
// - PNG with a palette (the screen has some 15 colours) and the Up filter: a pixel equal to the one above gives a 0, two
//   pixels are compared as one 32 bit word; deflate codes only runs of equal bytes (distance 1, fixed Huffman codes), the
//   Adler32 of a run of zeros is added at once. More than 256 colours: RGB with the same Up filter and runs.
// - The file goes out of a 32 KB buffer, written whole (sector aligned), its IDAT chunks end on the buffer end.
// - BMP: header (72 bytes, pixel data offset 72) and pixels in one word aligned buffer (usb_shot_file, the copy of the
//   interrupt goes right behind the header); the file is allocated in one piece (f_expand, FF_USE_EXPAND 1 in ffconf.h)
//   and written with one multi block command of the card, without it with one f_write.
// - #TIME gives open, write (PNG: coding + writing) and close times.

#define PN_FBUF        32768
typedef unsigned long long __attribute__((may_alias)) pn_u64;     //v1.01k3: 8 byte loads of the pixels
#define PN_FEND        (pn_fbuf + PN_FBUF - 4)     //the data of an IDAT chunk ends here (its CRC behind it)

static uint32 pn_fbuf32[PN_FBUF / 4];
#define pn_fbuf        ((uint8 *)pn_fbuf32)
static uint8  pn_map[65536];                        //RGB565 -> palette index (only for the colours found)
static uint32 pn_seen[65536 / 32];                  //colours found
static uint16 pn_plte[256];
static uint32 pn_crc_table[256];
static uint16 pn_lit_code[288];                     //fixed Huffman codes, bit reversed (deflate sends them MSB first)
static uint8  pn_lit_len[288];
static uint8  pn_len_sym[259];                      //match length 3..258 -> its length code index 0..28
static uint8  pn_ready = 0;

#if 0 //v1.01l8: the whole DRAM is cached (mmu_setup)
//v1.01l7: the address range of the photo work buffers (screen copy + BMP, PNG tables and output) for the D-cache
//(fnirsi_1013d_scope.c mmu_setup): the lowest start and the highest end of them
void shot_cache_range(uint32 *start, uint32 *end)
{
  const uint32 a[8][2] =
  {
    { (uint32)usb_shot_file, sizeof(usb_shot_file) }, { (uint32)pn_fbuf32, sizeof(pn_fbuf32) },
    { (uint32)pn_map, sizeof(pn_map) },               { (uint32)pn_seen, sizeof(pn_seen) },
    { (uint32)pn_plte, sizeof(pn_plte) },             { (uint32)pn_crc_table, sizeof(pn_crc_table) },
    { (uint32)pn_lit_code, sizeof(pn_lit_code) },     { (uint32)pn_len_sym, sizeof(pn_len_sym) }
  };
  uint32 i, s = 0xFFFFFFFF, e = 0;

  for(i = 0; i < 8; i++)
  {
    if(a[i][0] < s)
      s = a[i][0];

    if((a[i][0] + a[i][1]) > e)
      e = a[i][0] + a[i][1];
  }

  *start = s;
  *end   = e;
}
#endif

static FIL   *pn_fp;
static uint8 *pn_cs;                                //start of the IDAT chunk being filled
static int32  pn_err;

static const uint16 pn_len_base[29]  = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99,
                                         115, 131, 163, 195, 227, 258 };
static const uint8  pn_len_extra[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };

static void pn_init_tables(void)
{
  uint32 i, k, c, r, l;

  if(pn_ready)
    return;

  for(i = 0; i < 256; i++)
  {
    c = i;

    for(k = 0; k < 8; k++)
      c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);

    pn_crc_table[i] = c;
  }

  for(i = 0; i < 288; i++)
  {
    if(i < 144)      { c = 0x30 + i;          l = 8; }
    else if(i < 256) { c = 0x190 + (i - 144); l = 9; }
    else if(i < 280) { c = i - 256;           l = 7; }
    else             { c = 0xC0 + (i - 280);  l = 8; }

    for(r = 0, k = 0; k < l; k++)
      r = (r << 1) | ((c >> k) & 1);

    pn_lit_code[i] = (uint16)r;
    pn_lit_len[i]  = (uint8)l;
  }

  for(i = 3, k = 0; i <= 258; i++)
  {
    while((k < 28) && (pn_len_base[k + 1] <= i))
      k++;

    pn_len_sym[i] = (uint8)k;
  }

  pn_ready = 1;
}

static uint32 pn_crc(uint32 crc, const uint8 *d, uint32 n)
{
  while(n--)
    crc = pn_crc_table[(crc ^ *d++) & 0xFF] ^ (crc >> 8);

  return(crc);
}

static void pn_be32(uint8 *d, uint32 v)
{
  d[0] = (uint8)(v >> 24);
  d[1] = (uint8)(v >> 16);
  d[2] = (uint8)(v >> 8);
  d[3] = (uint8)v;
}

static void pn_flush(uint32 n)
{
  UINT w;

  if(!pn_err && ((f_write(pn_fp, pn_fbuf, n, &w) != FR_OK) || (w != n)))
    pn_err = 1;
}

//A whole chunk at p (length, type, data already at p + 8, CRC), returns the end
static uint8 *pn_chunk_close(uint8 *p, const char *type, uint32 n)
{
  pn_be32(p, n);
  memcpy(p + 4, type, 4);
  pn_be32(p + 8 + n, pn_crc(0xFFFFFFFF, p + 4, n + 4) ^ 0xFFFFFFFF);

  return(p + 12 + n);
}

//The IDAT data reached PN_FEND: close the chunk, write the full buffer, the next chunk starts at the buffer start
static uint8 *pn_chunk_full(uint8 *op)
{
  pn_chunk_close(pn_cs, "IDAT", op - (pn_cs + 8));
  pn_flush(PN_FBUF);
  pn_cs = pn_fbuf;

  return(pn_fbuf + 8);
}

//Bit output with the state in locals (bb bits, bc their count, op output pointer)
#define PN_BITS(v, n)       do { bb |= (uint32)(v) << bc; bc += (n);                                                     \
                                 while(bc >= 8) { *op++ = (uint8)bb; bb >>= 8; bc -= 8;                                   \
                                                  if(op >= PN_FEND) op = pn_chunk_full(op); } } while(0)
#define PN_LIT(v)           PN_BITS(pn_lit_code[(v)], pn_lit_len[(v)])
#define PN_MATCH(l)         do { uint32 s_ = pn_len_sym[(l)];                                                            \
                                 PN_LIT(257 + s_);                                                                        \
                                 if(pn_len_extra[s_]) PN_BITS((l) - pn_len_base[s_], pn_len_extra[s_]);                    \
                                 PN_BITS(0, 5); } while(0)     /* distance 1: code 0 */
//The pending repeats of the last byte: matches of up to 258, the rest (1 or 2) as literals
#define PN_RUN_FLUSH()      do { while(rc) { if(rc >= 3) { uint32 l_ = (rc > 258) ? 258 : rc; PN_MATCH(l_); rc -= l_; }  \
                                             else { PN_LIT(pb); rc--; } } } while(0)
//One byte of the filtered stream
#define PN_FEED(v)          do { uint32 v_ = (v);                                                                        \
                                 ad_a += v_; if(ad_a >= 65521) ad_a -= 65521;                                             \
                                 ad_b += ad_a; if(ad_b >= 65521) ad_b -= 65521;                                           \
                                 if(v_ == pb) rc++; else { PN_RUN_FLUSH(); PN_LIT(v_); pb = v_; } } while(0)
//n zero bytes: Adler32 b grows by n * a, a stays
#define PN_ZEROS(n)         do { uint32 n_ = (n);                                                                        \
                                 ad_b = (ad_b + (n_ * ad_a)) % 65521;                                                     \
                                 if(pb == 0) rc += n_; else { PN_RUN_FLUSH(); PN_LIT(0); pb = 0; rc += n_ - 1; } } while(0)

#define PN_R8(c)            ((((c) >> 8) & 0xF8) | ((c) >> 13))
#define PN_G8(c)            ((((c) >> 3) & 0xFC) | (((c) >> 9) & 0x03))
#define PN_B8(c)            ((((c) << 3) & 0xF8) | (((c) >> 2) & 0x07))

//The copied screen (SHOT_PIXELS, RGB565, top row first) as PNG. t: open / write / close ms. 0 when written.
static int32 shot_write_png(const char *path, uint32 *t)
{
  static const uint8 sig[8] = { 0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A };
  const uint32 *px = (const uint32 *)SHOT_PIXELS;
  FIL     fp;
  uint8  *op;
  uint32  bb = 0, bc = 0, ad_a = 1, ad_b = 0, pb = 0x100, rc = 0;
  uint32  n = 0, i, y, w, u, c, a, last, zeros, t0, pal;
  int32   result = -1;

  t[0] = t[1] = t[2] = 0;
  t0 = timer0_get_ticks();

  pn_init_tables();

  if(f_open(&fp, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
  {
    t[0] = timer0_get_ticks() - t0;
    return(-1);
  }

  t[0] = timer0_get_ticks() - t0;
  t0 = timer0_get_ticks();

  pn_fp  = &fp;
  pn_err = 0;

  //Colours of the screen (a pixel pair equal to the last one is skipped)
  memset(pn_seen, 0, sizeof(pn_seen));

  for(i = 0, last = 0xFFFFFFFF; (i < (PICTURE_DATA_SIZE / 4)) && (n <= 256); i++)
  {
    w = px[i];

    if(w == last)
      continue;

    last = w;

    for(u = 0; u < 2; u++, w >>= 16)
    {
      c = w & 0xFFFF;

      if(!(pn_seen[c >> 5] & (1u << (c & 31))))
      {
        if(n == 256)
        {
          n = 257;
          break;
        }

        pn_seen[c >> 5] |= 1u << (c & 31);
        pn_map[c]  = (uint8)n;
        pn_plte[n] = (uint16)c;
        n++;
      }
    }
  }

  pal = (n <= 256);

  //Signature, IHDR, PLTE
  memcpy(pn_fbuf, sig, 8);
  op = pn_fbuf + 8;
  pn_be32(op + 8, 800);
  pn_be32(op + 12, 480);
  op[16] = 8;                 //8 bits (index or channel)
  op[17] = pal ? 3 : 2;       //palette or RGB
  op[18] = 0;
  op[19] = 0;
  op[20] = 0;
  op = pn_chunk_close(op, "IHDR", 13);

  if(pal)
  {
    for(i = 0; i < n; i++)
    {
      c = pn_plte[i];
      op[8 + (i * 3)]     = PN_R8(c);
      op[8 + (i * 3) + 1] = PN_G8(c);
      op[8 + (i * 3) + 2] = PN_B8(c);
    }

    op = pn_chunk_close(op, "PLTE", n * 3);
  }

  //The IDAT data: zlib header (deflate, 32 KB window), one final block of the fixed codes
  pn_cs = op;
  op += 8;
  PN_BITS(0x78, 8);
  PN_BITS(0x01, 8);
  PN_BITS(1, 1);
  PN_BITS(1, 2);

  //One place for each of the coding steps (the macros are big: -O3 copies them to every use)
  for(y = 0; (y < 480) && !pn_err; y++)
  {
    const uint32 *cur = &px[y * 400];
    const uint32 *up  = cur - 400;
    int32 x;

    zeros = 0;

    //x = -1: the filter byte (first row None, the others Up), then the pixel pairs
    for(x = -1; x < 400; x++)
    {
      uint8  v[6];
      uint32 k = 0, j;

      if(x < 0)
        v[k++] = y ? 2 : 0;
      else
      {
#if 0 //v1.01k3: first two pairs at once
        w = cur[x];
        a = 0;
#endif
        //v1.01k3: two pixel pairs (8 bytes, aligned: the pixels start at byte 72) with one double load each, while they
        //equal the ones above (fewer of the slow memory accesses; the same bytes come out)
        if(y && !(x & 1) && (x < 399) && (*(const pn_u64 *)&cur[x] == *(const pn_u64 *)&up[x]))
        {
          zeros += pal ? 4 : 12;
          x++;
          continue;
        }

        w = cur[x];
        a = 0;

        if(y)
        {
          a = up[x];

          //Both pixels as the ones above: zeros (counted, coded at once)
          if(w == a)
          {
            zeros += pal ? 2 : 6;
            continue;
          }
        }

        for(u = 0; u < 2; u++, w >>= 16, a >>= 16)
        {
          c    = w & 0xFFFF;
          last = a & 0xFFFF;

          if(pal)
            v[k++] = !y ? pn_map[c] : (c == last) ? 0 : ((pn_map[c] - pn_map[last]) & 0xFF);
          else if(!y)
          {
            v[k++] = PN_R8(c);
            v[k++] = PN_G8(c);
            v[k++] = PN_B8(c);
          }
          else
          {
            v[k++] = (PN_R8(c) - PN_R8(last)) & 0xFF;
            v[k++] = (PN_G8(c) - PN_G8(last)) & 0xFF;
            v[k++] = (PN_B8(c) - PN_B8(last)) & 0xFF;
          }
        }
      }

      if(zeros)
      {
        PN_ZEROS(zeros);
        zeros = 0;
      }

      for(j = 0; j < k; j++)
        PN_FEED(v[j]);
    }

    if(zeros)
      PN_ZEROS(zeros);
  }

  //End: pending run, end of block, to a byte, Adler32 (big endian)
  PN_RUN_FLUSH();
  PN_LIT(256);

  if(bc)
    PN_BITS(0, 8 - bc);

  w = (ad_b << 16) | ad_a;
  PN_BITS(w >> 24, 8);
  PN_BITS((w >> 16) & 0xFF, 8);
  PN_BITS((w >> 8) & 0xFF, 8);
  PN_BITS(w & 0xFF, 8);

  //The last IDAT chunk, IEND, the rest of the buffer
  op = pn_chunk_close(pn_cs, "IDAT", op - (pn_cs + 8));

  if((op + 12) > (pn_fbuf + PN_FBUF))
  {
    pn_flush(op - pn_fbuf);
    op = pn_fbuf;
  }

  op = pn_chunk_close(op, "IEND", 0);
  pn_flush(op - pn_fbuf);

  if(!pn_err)
    result = 0;

  t[1] = timer0_get_ticks() - t0;
  t0 = timer0_get_ticks();

  if(f_close(&fp) != FR_OK)
    result = -1;

  t[2] = timer0_get_ticks() - t0;

  return(result);
}

//The copied screen as BMP (header 72 bytes in front of the pixels). t: open / write / close ms. 0 when written.
#if 0 //v1.01k3: + the write path
static int32 shot_write_bmp(const char *path, uint32 *t)
#endif
static int32 shot_write_bmp(const char *fname, uint32 *t, uint32 *path)
{
  uint8 *h = (uint8 *)usb_shot_file;
  uint32 total = SHOT_HDR + PICTURE_DATA_SIZE, t0;
  uint32 done = 0;
  FIL    fp;
  int32  result = -1;

  t[0] = t[1] = t[2] = 0;

  //The scope's header with the pixel data at 72 (two bytes more, the pixels stay word aligned)
  memcpy(h, bmpheader, PICTURE_HEADER_SIZE);
  h[70] = 0;
  h[71] = 0;
  h[2]  = total & 0xFF;
  h[3]  = (total >> 8) & 0xFF;
  h[4]  = (total >> 16) & 0xFF;
  h[5]  = (total >> 24) & 0xFF;
  h[10] = SHOT_HDR;
  h[11] = 0;
  h[12] = 0;
  h[13] = 0;

  t0 = timer0_get_ticks();

  if(f_open(&fp, fname, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
  {
    t[0] = timer0_get_ticks() - t0;
    return(-1);
  }

  t[0] = timer0_get_ticks() - t0;
  t0 = timer0_get_ticks();

#if 0 //v1.01k3: scope_fast_write (also SAVE PICTURE / WAVE), a failed run in pieces of 128 sectors, the path in #TIME
#if FF_USE_EXPAND
  //One contiguous piece (the FAT written once), then all sectors with one multi block command
  if(f_expand(&fp, total, 1) == FR_OK)
  {
    FATFS *fs = fp.obj.fs;

    if(sd_card_write(fs->database + ((LBA_t)fs->csize * (fp.obj.sclust - 2)), SHOT_SECTORS, (uint8 *)usb_shot_file) == SD_OK)
      done = 1;
  }
#endif

  //Without it (or when it failed): one f_write of the whole file from the aligned buffer
  if(!done)
  {
    if((f_lseek(&fp, 0) == FR_OK) && (f_write(&fp, usb_shot_file, total, &w) == FR_OK) && (w == total))
      done = 1;
  }
#endif
  //v1.01k3: f_expand scans the whole FAT (from the last cluster round to it), so a second try would find nothing more
  {
    SCOPE_FWSEG sg[1] = { { (const uint8 *)usb_shot_file, total } };

    if(scope_fast_write(&fp, sg, 1, path, 0) == FR_OK)
      done = 1;
  }

  t[1] = timer0_get_ticks() - t0;
  t0 = timer0_get_ticks();

  if(done)
    result = 0;

  if(f_close(&fp) != FR_OK)
    result = -1;

  t[2] = timer0_get_ticks() - t0;

  return(result);
}

static uint32 shot_bmp_path = 0;     //v1.01k3: SCOPE_FW_* of the last BMP

//v1.01k2: the photo as BMP, PNG or both (as k1, with the times of open / write / close). base gets the name without
//extension, done bit 0 BMP written, bit 1 PNG written; t[0..2] BMP, t[3..5] PNG. 0 when all asked files were written.
static int32 shot_save_files(char *base, uint32 *done, uint32 *t)
{
  DIR     dir;
  FILINFO fno;
  char    path[64];
  char   *p;
  uint32  max = 0;
  uint32  n, k;
  int32   result = 0;
  uint32  fmt = (usb_photo_format <= 2) ? usb_photo_format : 0;

  base[0] = 0;
  *done   = 0;

  for(k = 0; k < 6; k++)
    t[k] = 0;

  //Own folder, made when not there
  f_mkdir("\\picture");

  //Next number: highest leading number of the files in the folder + 1 (BMP and PNG count together)
  if(f_opendir(&dir, "\\picture") == FR_OK)
  {
    while((f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
    {
      for(k = 0, n = 0; (fno.fname[k] >= '0') && (fno.fname[k] <= '9') && (k < 9); k++)
        n = (n * 10) + (fno.fname[k] - '0');

      if(k && (n > max))
        max = n;
    }

    f_closedir(&dir);
  }

  //Name: number, with the clock on the date and time
  p = shot_put_num(base, max + 1, 4);

  if(onoffRTC)
  {
    uint8 r[7];

    rtc_read_regs(r);

    *p++ = '_';
    p = shot_put_num(p, 2000 + shot_bcd(r[6]), 4);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[5] & 0x1F), 2);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[4] & 0x3F), 2);
    *p++ = '_';
    p = shot_put_num(p, shot_bcd(r[2] & 0x3F), 2);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[1] & 0x7F), 2);
    *p++ = '-';
    p = shot_put_num(p, shot_bcd(r[0] & 0x7F), 2);
  }

  *p = 0;

  if(fmt != 1)
  {
    my_strcpy(path, "\\picture\\");
    my_strcat(path, base);
    my_strcat(path, ".bmp");

    if(shot_write_bmp(path, &t[0], &shot_bmp_path) == 0)     //v1.01k3: + the path
      *done |= 1;
    else
      result = -1;
  }

  if(fmt != 0)
  {
    my_strcpy(path, "\\picture\\");
    my_strcat(path, base);
    my_strcat(path, ".png");

    if(shot_write_png(path, &t[3]) == 0)
      *done |= 2;
    else
    {
      f_unlink(path);
      result = -1;
    }
  }

  return(result);
}

//"#TIME BMP 123 ms (open 1, write 100, close 22)" (one send in a loop: usb_CDC_send_text is copied in by -O3)
//v1.01k3: BMP with the write path after the write time: "write 158 direct" (one contiguous piece, sectors to the card),
//"direct parts" (a run in pieces of 128 sectors), "no expand" (no contiguous space: f_write), "f_write" (card write failed)
static void shot_send_time(const char *what, const uint32 *t, int32 path)
{
  static const char *txt[4] = { " ms (open ", ", write ", ", close ", ")\n" };
  static const char *pth[4] = { " direct", " direct parts", " no expand", " f_write" };
  char   num[12];
  uint32 k, v;

  usb_CDC_send_text("#TIME ");
  usb_CDC_send_text(what);
  usb_CDC_send_text(" ");

  for(k = 0; k < 4; k++)
  {
    v = k ? t[k - 1] : (t[0] + t[1] + t[2]);
    shot_put_num(num, v, 1);
    usb_CDC_send_text(num);

    if((k == 2) && (path >= 0) && (path < 4))
      usb_CDC_send_text(pth[path]);

    usb_CDC_send_text(txt[k]);
  }
}

//Write a waiting copy and answer the PC. Not in an interrupt.
void usb_screenshot_service(void)
{
  char   base[40];
  uint32 done, t[6];
  int32  r;

  //A "p" while the last copy was still waiting
  if(usb_screenshot_busy_reply && !usb_screenshot_writing)
  {
    usb_screenshot_busy_reply = 0;
    usb_CDC_send_text("#BUSY\n#END\n");
    usb_CDC_in_ep_callback();
  }

  if(!usb_screenshot_request || usb_screenshot_writing)
    return;

  usb_screenshot_writing = 1;

  r = shot_save_files(base, &done, t);

  //#FOTO, a #FILE line per written file with its times, #ERR when an asked file failed
  if(done)
    usb_CDC_send_text("#FOTO\n");

  if(done & 1)
  {
    usb_CDC_send_text("#FILE ");
    usb_CDC_send_text(base);
    usb_CDC_send_text(".bmp\n");
    shot_send_time("BMP", &t[0], (int32)shot_bmp_path);     //v1.01k3
  }

  if(done & 2)
  {
    usb_CDC_send_text("#FILE ");
    usb_CDC_send_text(base);
    usb_CDC_send_text(".png\n");
    shot_send_time("PNG", &t[3], -1);     //v1.01k3
  }

  if(r != 0)
    usb_CDC_send_text("#ERR\n");

  usb_CDC_send_text("#END\n");
  usb_CDC_in_ep_callback();

  //Free for the next copy
  usb_screenshot_request = 0;
  usb_screenshot_writing = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_remove_item_from_thumbnails(uint32 delete)
{
  //Set the index to the next item
  uint32 nextindex = viewcurrentindex + 1;

  //Calculate the number of items to move
  uint32 count = (viewavailableitems - nextindex);

  //v1.01i1: its name goes too (names.txt is written with the thumbnail file)
  scope_name_put(viewtype, viewfilenumberdata[viewcurrentindex], "");

  //Only delete the file when requested
  if(delete)
  {
    //Set the name in the global buffer for message display
    strcpy(viewfilename, viewthumbnaildata[viewcurrentindex].filename);

    //Delete the file from the SD card
    if(f_unlink(viewfilename) != FR_OK)
    {
      //Signal unable to create the file
      scope_display_file_status_message(MESSAGE_FILE_DELETE_FAILED, 0);
    }
  }

  //Bump all the entries in the file number list down
  memmove(&viewfilenumberdata[viewcurrentindex], &viewfilenumberdata[nextindex], count * sizeof(uint16));

  //Bump the thumbnails down to erase the removed one
  memmove(&viewthumbnaildata[viewcurrentindex], &viewthumbnaildata[nextindex], count * sizeof(THUMBNAILDATA));

  //One less item available
  viewavailableitems--;

  //Clear the freed up slot
  viewfilenumberdata[viewavailableitems] = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------

int32 scope_load_trace_data(void)
{
  //For info of waveform mishmash error  
  //int8 str[19];  
  //Point to the file numbers
  uint16 *fnptr = (uint16 *)viewfilenumberdata;
  uint32 result;

  //v1.01d3: the trace buffers get a saved record: their 12 bit rest and measurements no longer belong to them
  acal_frac_clear();

  //v1.01i1: a name written in the file without a names.txt entry (copied from another card) is taken over
  scope_name_adopt(viewtype, fnptr[viewcurrentindex]);

  //Setup the file name for this view item
  scope_print_file_name(fnptr[viewcurrentindex]);

  //Try to open the file for reading
  result = f_open(&viewfp, viewfilename, FA_READ);

  //Check if file opened ok
  if(result == FR_OK)
  {
    //Checks on correct number of bytes read might be needed
    //Load the setup data to the file setup data buffer
    if((result = f_read(&viewfp, (uint8 *)viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
    {
      //Copy the loaded data to the settings
      scope_restore_setup_from_file();

      //Check if the version of the file is wrong
      if(viewfilesetupdata[1] != WAVEFORM_FILE_VERSION)
      {
        //No need to load the rest of the data
        //result = WAVEFORM_FILE_ERROR;

        //Show the user the file is not correct
        scope_display_file_status_message(MESSAGE_WAV_VERSION_MISMATCH, 0);
        
        //Show the additional info of error
        scope_display_file_status_message(MESSAGE_ERROR_VERSION_MISMATCH, 1);     
      }
      else
      {
        //v1.01k0: the record length of the file (display, measurements, cursors, decoder, CSV)
        scope_wave_samples_apply(f_size(&viewfp));

        //Load the channel 1 sample data      
        if((result = f_read(&viewfp, (uint8 *)channel1tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)//3000
        {
          //Load the channel 2 sample data
          if((result = f_read(&viewfp, (uint8 *)channel2tracebuffer, SAMPLE_COUNT, 0)) == FR_OK)//3000
          {
            //Do a check on file validity
            if((result = scope_check_waveform_file()) == 0)
            {
              //Switch to stopped and waveform viewing mode
              scopesettings.runstate = 0;
              scopesettings.waveviewmode = 1;
              //waveviewmode - trigger position always been found
              //disp_have_trigger = 1;
                      
              //Show the normal scope screen
              scope_setup_main_screen();

              //display the trace data
              scope_display_trace_data();
            }
            else
            {
              //Checksum error so signal that to the user
              result = WAVEFORM_FILE_ERROR;

              //Show the user the file is not correct
              scope_display_file_status_message(MESSAGE_WAV_CHECKSUM_ERROR, 0);
            }
          }
        }
      }
    }

    //Done with the file so close it
    f_close(&viewfp);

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

  //Check if all went well
  if(result == FR_OK)
  {
    //Tell it to the caller
    return(VIEW_TRACE_LOAD_OK);
  }

  //Remove the current item from the thumbnails and delete the item from disk
  scope_remove_item_from_thumbnails(1);

  //Save the thumbnail file
  scope_save_thumbnail_file();

  return(VIEW_TRACE_LOAD_ERROR);
}

//----------------------------------------------------------------------------------------------------------------------------------

int32 scope_load_bitmap_data(void)
{
  uint32 result;

  //Set the name in the global buffer for message display
  strcpy(viewfilename, viewthumbnaildata[viewcurrentindex].filename);

  //Try to open the file for reading
  result = f_open(&viewfp, viewfilename, FA_READ);

  //Check if file opened ok
  if(result == FR_OK)
  {
    //Read the bitmap header to verify if the bitmap can be displayed
    result = f_read(&viewfp, viewbitmapheader, PICTURE_HEADER_SIZE, 0);

    //Check if still ok to proceed
    if(result == FR_OK)
    {
      //Check if the header matches what it should be
      if(memcmp(viewbitmapheader, bmpheader, PICTURE_HEADER_SIZE) == 0)
      {
        //Load the bitmap data directly onto the screen
        result = f_read(&viewfp, (uint8 *)maindisplaybuffer, PICTURE_DATA_SIZE, 0);
      }
      else
      {
        //Signal a header mismatch detected
        result = PICTURE_HEADER_MISMATCH;

        //Show the user the file is not correct
        scope_display_file_status_message(MESSAGE_BMP_HEADER_MISMATCH, 0);
      }
    }

    //Done with the file so close it
    f_close(&viewfp);

    //Check if one of the reads failed
    if((result != FR_OK) && (result != PICTURE_HEADER_MISMATCH))
    {
      //Signal unable to read from the file
      scope_display_file_status_message(MESSAGE_FILE_READ_FAILED, 0);
    }
  }
  else
  {
    //Signal unable to open the file
    scope_display_file_status_message(MESSAGE_FILE_OPEN_FAILED, 0);
  }

  //Check if all went well
  if(result == FR_OK)
  {
    //Tell it to the caller
    return(VIEW_BITMAP_LOAD_OK);
  }

  //Remove the current item from the thumbnails and delete the item from disk
  scope_remove_item_from_thumbnails(1);

  //Save the thumbnail file
  scope_save_thumbnail_file();

  return(VIEW_BITMAP_LOAD_ERROR);
}

//----------------------------------------------------------------------------------------------------------------------------------

int32 load_picture(const char* filename)
{
  uint32 result;
  //uint32 x = 300;
  //display_set_font(&font_2);

  //Set the name in the global buffer for message display
  //strcpy(viewfilename, viewthumbnaildata[viewcurrentindex].filename);

  //Try to open the file for reading
  result = f_open(&viewfp, filename, FA_READ);

  //Check if file opened ok
  if(result == FR_OK)
  {
    //Read the bitmap header to verify if the bitmap can be displayed
    result = f_read(&viewfp, viewbitmapheader, PICTURE_HEADER_SIZE, 0);

    //Check if still ok to proceed
    if(result == FR_OK)
    {
      //Check if the header matches what it should be
      if(memcmp(viewbitmapheader, bmpheader, PICTURE_HEADER_SIZE) == 0)
      {
        //Load the bitmap data directly onto the screen
        result = f_read(&viewfp, (uint8 *)maindisplaybuffer, PICTURE_DATA_SIZE, 0);
      }
      else
      {
        //Signal a header mismatch detected
        result = PICTURE_HEADER_MISMATCH;

        //Show the user the file is not correct
        scope_display_file_status_message(MESSAGE_BMP_HEADER_MISMATCH, 0);
        //display_set_fg_color(RED_COLOR);
        //display_text(300, 200, "MESSAGE_BMP_HEADER_MISMATCH");
        //timer0_delay(3000);
      }
    }

    //Done with the file so close it
    f_close(&viewfp);

    //Check if one of the reads failed
    if((result != FR_OK) && (result != PICTURE_HEADER_MISMATCH))
    {
      //Signal unable to read from the file
      scope_display_file_status_message(MESSAGE_FILE_READ_FAILED, 0);
      //display_set_fg_color(RED_COLOR);
      //display_text(300, 215, "MESSAGE_FILE_READ_FAILED");
      //timer0_delay(3000);
    }
  }
  else
  {
    //Signal unable to open the file
    scope_display_file_status_message(MESSAGE_FILE_OPEN_FAILED, 0);
    //display_set_fg_color(RED_COLOR);
    //display_text(300, 230, "MESSAGE_FILE_OPEN_FAILED");
    //display_set_fg_color(YELLOW_COLOR);
    //display_text(250, 250, "Please copy the update.bmp file to the SD card.");
    //timer0_delay(5000);
  }

  //Check if all went well
  if(result == FR_OK)
  {
    //If developer mode skip delay
    if (!dev_mode) timer0_delay(2000);
    //Tell it to the caller
    return(VIEW_BITMAP_LOAD_OK);
  }

  return(VIEW_BITMAP_LOAD_ERROR);
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.00v7: the name of the shown saved file (viewcurrentindex) at x, y in the current font and color: without the folder,
//with the date and time when the RTC is on
void scope_display_saved_file_name(uint32 x, uint32 y)
{
  //v1.01i1: the name of the file (or its number) and the time stamp
  {
    char nm[64];

    scope_name_adopt(viewtype, viewfilenumberdata[viewcurrentindex]);
    scope_file_show_name(nm, &viewthumbnaildata[viewcurrentindex], viewtype, 720 - (int32)x, 0);
    display_text(x, y, nm);
    return;
  }

  int8 *fn = viewthumbnaildata[viewcurrentindex].filename;
  int8 *p, *s = fn;

  if(onoffRTC)
  {
    decodethumbnailfilename(fn);
    display_text(x, y, filenameRTC);
    return;
  }

  for(p=fn;*p;p++)
  {
    if(*p == '\\')
      s = p + 1;
  }

  display_text(x, y, s);
}

//v1.00v5: the picture type of the active view
uint32 scope_picture_view_type(void)
{
  return(bode_is_active() ? VIEW_TYPE_BODE_PICTURE : spectrum_is_active() ? VIEW_TYPE_SPECTRUM_PICTURE : VIEW_TYPE_PICTURE);
}

void scope_sync_thumbnail_files(void)
{
  uint32 save = 0;

  //Handle the two types of list files
  for(viewtype=0;viewtype<VIEW_MAX_TYPES;viewtype++)
  {
    //Load the thumbnail file for this type
    if(scope_load_thumbnail_file() != 0)
    {
      //Loading the thumbnail file failed so no sense in going on for this type
      continue;
    }

    //Go through the items in the thumbnail file and check if the needed files still exist on the SD card
    for(viewcurrentindex=0;viewcurrentindex<viewavailableitems;)
    {
      //Set the name in the global buffer for message display
      strcpy(viewfilename, viewthumbnaildata[viewcurrentindex].filename);

      //Try to open the file. On failure remove it from the lists
      if(f_open(&viewfp, viewfilename, FA_READ) == FR_NO_FILE)
      {
        //Remove the current item from the thumbnails without delete, since it is already removed from the SD card
        scope_remove_item_from_thumbnails(0);

        //Signal saving of the thumbnail file is needed
        save = 1;
      }
      else
      {
        //File exists so close it
        f_close(&viewfp);
        
        //Point to the next item. Only needed if item still exists, because it is removed from the list otherwise
        viewcurrentindex++;
      }
    }

    //Check if there was a change
    if(save)
    {
      //Save the thumbnail file if so
      scope_save_thumbnail_file();
    }
  }
  //viewcurrentindex = 0; //0-points to the last in the row
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_initialize_and_display_thumbnails(void)
{
  //No pages yet
  viewpages = 0;

  //Calculate the number of pages available, based on number of items per page. 0 means 1 page
  //available items starts with 1 and with 16 items it would result in pages being 1, so need to subtract 1 before dividing
  if(viewavailableitems)
  {
    viewpages = (viewavailableitems - 1) / VIEW_ITEMS_PER_PAGE;
  }

  //Need to check if the current page is still valid
  if(viewpage > viewpages)
  {
    //Page no longer valid then use last page
    viewpage = viewpages;
  }

  //Display the thumbnails
  scope_display_thumbnails();
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_thumbnails(void)
{
  PTHUMBNAILDATA thumbnaildata;

  //Determine the first index based on the current page
  uint32 index = viewpage * VIEW_ITEMS_PER_PAGE;

  //Start with first item for drawing
  uint32 xpos = VIEW_ITEM_XSTART;
  uint32 ypos = VIEW_ITEM_YSTART;

  uint32 button, x, y;

  //Set black color for background
  display_set_fg_color(BLACK_COLOR);

  //Clear the thumbnail display area
  display_fill_rect(0, 0, 730, 480); //733

  //Check if there are items to display
  if(viewavailableitems)
  {
    //Determine the available items for the current page
    if(viewpage < viewpages)
    {
      //Not on the last page so full set available
      viewitemsonpage = VIEW_ITEMS_PER_PAGE;
    }
    else
    {
      //Get the remainder of items for the last page
      uint32 nofitems = viewavailableitems % VIEW_ITEMS_PER_PAGE;

      //See if a fraction of the max items per page is available
      if(nofitems)
      {
        //If so only display these
        viewitemsonpage = nofitems;
      }
      else
      {
        //If the remainder is zero there are max number of items on the last page
        viewitemsonpage = VIEW_ITEMS_PER_PAGE;
      }
    }

    //Determine the last index based on the available items on the current page
    uint32 lastindex = index + viewitemsonpage;

    //Draw the available items on the screen
    while(index < lastindex)
    {
      //Create a nicer thumbnail by drawing the menu buttons and some extra lines
      y = ypos + 1;

      //Main menu button blue
      display_set_fg_color(0x00000078);
      display_fill_rect(xpos, y, 20, 8);

      //Speed text
      display_fill_rect(xpos + 112, y, 10, 8);

      //Channel 1 button
      display_set_fg_color(CHANNEL1_COLOR);
      display_fill_rect(xpos + 38, y, 8, 8);

      //Channel 2 button
      display_set_fg_color(CHANNEL2_COLOR);
      display_fill_rect(xpos + 65, y, 8, 8);

      //Trigger menu button
      display_fill_rect(xpos + 132, y, 8, 8);

      //Battery
      display_fill_rect(xpos + 160, y, 8, 4);

      //Light grey for the buttons
      display_set_fg_color(0x00303030);

      x = xpos + 173;
      y = ypos + 3;

      //Draw the right buttons
      for(button=0;button<8;button++)
      {
        display_fill_rect(x, y, 8, 10);

        y += 15;
      }

      //Set grey color for trace border
      display_set_fg_color(0x00909090);
      display_draw_rect(xpos + 2, ypos + 11, VIEW_ITEM_WIDTH - 13, VIEW_ITEM_HEIGHT - 25);

      //Draw a grid
      display_set_fg_color(0x00606060);

      //Draw the center lines
      display_draw_horz_line(ypos + 60, xpos + 3, xpos + 169);
      display_draw_vert_line(xpos + 86, ypos + 12, ypos + VIEW_ITEM_HEIGHT - 16);

      //Point to the current thumbnail
      thumbnaildata = &viewthumbnaildata[index];

      //Display the thumbnail
      
      //Acquisition button, changing the color of the button depending on the time base mode (long- short)
      if(thumbnaildata->long_mode)display_set_fg_color(ORANGE_COLOR); else display_set_fg_color(GREEN_COLOR);
      display_fill_rect(xpos + 92, y-123, 8, 8);  //y-123 because of (Draw the right buttons) is y=8*15+3
      
      //v1.00v3: frequency response (2: phase pink in channel 1 data, gain cyan in channel 2 data) and spectrum (3: CH1 and
      //CH2 spectra) thumbnails over the whole width, no pointers
      if(thumbnaildata->xydisplaymode >= 2)
      {
        y = ypos + 12;

        if(thumbnaildata->channel1enable)
          scope_display_thumbnail_data(xpos + 3, xpos + 169, y, (thumbnaildata->xydisplaymode == 2) ? 0x00FF60C0 : CHANNEL1_COLOR, thumbnaildata->channel1data);

        if(thumbnaildata->channel2enable)
          scope_display_thumbnail_data(xpos + 3, xpos + 169, y, CHANNEL2_COLOR, thumbnaildata->channel2data);

        display_set_font(&font_2);
        display_set_fg_color(WHITE_COLOR);
        display_text(xpos + 120, ypos + 14, (int8 *)((thumbnaildata->xydisplaymode == 2) ? "Bode" : "FFT"));
      }
      //Need to make a distinction between normal display and xy display mode
      else if(thumbnaildata->xydisplaymode == 0)
      {
        //Normal mode
        //To avoid errors make sure the positions are in range
        //Data is read back from file so could be modified
        if(thumbnaildata->disp_xstart < 3)
        {
          thumbnaildata->disp_xstart = 3;
        }

        if(thumbnaildata->disp_xend > 169)
        {
          thumbnaildata->disp_xend = 169;
        }

        //Set the x start position based on the given start x.
        uint32 xs = xpos + thumbnaildata->disp_xstart;
        uint32 xe = xpos + thumbnaildata->disp_xend;

        //Offset the trace data to below the signal area border
        y = ypos + 12;

        //Check if channel 1 is enabled
        if(thumbnaildata->channel1enable)
        {
          scope_display_thumbnail_data(xs, xe, y, CHANNEL1_COLOR, thumbnaildata->channel1data);
        }

        //Check if channel 2 is enabled
        if(thumbnaildata->channel2enable)
        {
          scope_display_thumbnail_data(xs, xe, y, CHANNEL2_COLOR, thumbnaildata->channel2data);
        }
      }
      else
      {
        //xy display mode so set the trace color for it
        display_set_fg_color(XYMODE_COLOR);

        //Point to the data of the two channels
        uint8 *channel1data = thumbnaildata->channel1data;
        uint8 *channel2data = thumbnaildata->channel2data;

        //Start with first sample
        uint32 sample = 0;

        //Center the xy display
        uint32 y = ypos + 12;

        //Keep the samples in registers
        register uint32 x1, x2, y1, y2;

        //Load the first samples
        x1 = *channel1data + xpos;
        y1 = *channel2data + y;

        //Point to the next samples
        channel1data++;
        channel2data++;

        //Draw the trace
        while(sample < 172)
        {
          //Get second samples
          x2 = *channel1data + xpos;
          y2 = *channel2data + y;

          //Draw all the lines
          display_draw_line(x1, y1, x2, y2);

          //Swap the samples
          x1 = x2;
          y1 = y2;

          //Point to the next samples
          channel1data++;
          channel2data++;

          //One sample done
          sample++;
        }
      }

      //Set white color for item border
      display_set_fg_color(0x00808000);

      //Draw the border
      display_draw_rect(xpos, ypos, VIEW_ITEM_WIDTH, VIEW_ITEM_HEIGHT);

      //Need to make a distinction between normal display and xy display mode for displaying the pointers
      if(thumbnaildata->xydisplaymode == 0)
      {
        //Channel pointers position bases
        x = xpos + 3;
        y = ypos + 12;

        //Check if channel 1 is enabled
        if(thumbnaildata->channel1enable)
        {
          //Limit the position to the extremes
          if(thumbnaildata->channel1traceposition > 92)
          {
            thumbnaildata->channel1traceposition = 92;
          }

          //If so draw its pointer
          scope_thumbnail_draw_pointer(x, y + thumbnaildata->channel1traceposition, THUMBNAIL_POINTER_RIGHT, CHANNEL1_COLOR);
        }

        //Check if channel 2 is enabled
        if(thumbnaildata->channel2enable)
        {
          //Limit the position to the extremes
          if(thumbnaildata->channel2traceposition > 92)
          {
            thumbnaildata->channel2traceposition = 92;
          }

          //If so draw its pointer
          scope_thumbnail_draw_pointer(x, y + thumbnaildata->channel2traceposition, THUMBNAIL_POINTER_RIGHT, CHANNEL2_COLOR);
        }

        //Trigger level position base
        x = xpos + 170;

        //Limit the position to the extremes
        if(thumbnaildata->triggerverticalposition > 92)
        {
          thumbnaildata->triggerverticalposition = 92;
        }
    
        //Draw the trigger level pointer
        //Check if trigger channel 1 or channel 2 is use
        if(thumbnaildata->triggerchannel==0)
          {scope_thumbnail_draw_pointer(x, y + thumbnaildata->triggerverticalposition, THUMBNAIL_POINTER_LEFT, CHANNEL1_COLOR);}
            else {scope_thumbnail_draw_pointer(x, y + thumbnaildata->triggerverticalposition, THUMBNAIL_POINTER_LEFT, CHANNEL2_COLOR);}

        //Limit the position to the extremes
        if(thumbnaildata->triggerhorizontalposition < 3)
        {
          thumbnaildata->triggerhorizontalposition = 3;
        }
        else if(thumbnaildata->triggerhorizontalposition > 165)
        {
          thumbnaildata->triggerhorizontalposition = 165;
        }

        //Draw the trigger position pointer
        scope_thumbnail_draw_pointer(xpos + thumbnaildata->triggerhorizontalposition, y, THUMBNAIL_POINTER_DOWN, TRIGGER_COLOR);
      }
      else
      {
//Draw the pointers here
      }

      //Display the file name in the bottom left corner
      display_set_fg_color(WHITE_COLOR);
      display_set_font(&font_2);
      
#if 0 //v1.01i1: the name of the file instead of its number, shortened to the thumbnail
      if(onoffRTC) 
            {
            decodethumbnailfilename(thumbnaildata->filename);
            display_text(xpos + 7, ypos + 105, filenameRTC);
            }
            else display_text(xpos + 7, ypos + 105, thumbnaildata->filename);
#endif
      {
        char nm[64];

        scope_file_show_name(nm, thumbnaildata, viewtype, VIEW_ITEM_XNEXT - 14, 0);
        display_text(xpos + 7, ypos + 105, nm);
      }

      //Skip to next coordinates
      xpos += VIEW_ITEM_XNEXT;

      //Check if next row needs to be used
      if(xpos > VIEW_ITEM_XLAST)
      {
        //Reset x position to beginning of row
        xpos = VIEW_ITEM_XSTART;

        //Bump y position to next row
        ypos += VIEW_ITEM_YNEXT;
      }

      //Select next index
      index++;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_thumbnail_data(uint32 xstart, uint32 xend, uint32 ypos, uint32 color, uint8 *buffer)
{
  register uint32 x;
  register uint32 sample1, sample2;

  //Set the trace color
  display_set_fg_color(color);

  //Get the first sample
  sample1 = *buffer++;

  //Position it within the thumbnail on screen
  sample1 += ypos;

  //Do while the samples last
  for(x=xstart;x<xend;x++)
  {
    //Get the second sample
    sample2 = *buffer++;

    //Position it within the thumbnail on screen
    sample2 += ypos;

    //Draw the line for these samples
    display_draw_line(x, sample1, x + 1, sample2);

    //Swap the samples
    sample1 = sample2;
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_create_thumbnail(PTHUMBNAILDATA thumbnaildata)
{
  uint16 position;

  //Set the thumbnails filename
  strcpy(thumbnaildata->filename, viewfilename);

  //if RTCon add timestamp
  if(onoffRTC) 
    {
    readnameRTC();
    modnametoRTC(thumbnaildata->filename, filenameRTC);
    } else modnameClearRTC(thumbnaildata->filename);

  //v1.00v3: frequency response and spectrum thumbnails draw their own curves (xydisplaymode 2 / 3 marks them)
  if((viewtype == VIEW_TYPE_BODE) || (viewtype == VIEW_TYPE_BODE_PICTURE))
  {
    bode_fill_thumbnail(thumbnaildata);
    return;
  }

  if((viewtype == VIEW_TYPE_SPECTRUM) || (viewtype == VIEW_TYPE_SPECTRUM_PICTURE))
  {
    spectrum_fill_thumbnail(thumbnaildata);
    return;
  }

  //Calculate and limit pointer position for channel 1
  position = 441 - scopesettings.channel1.traceposition;

  //Limit on the top of the displayable region
  if(position < 44)
  {
    position = 44;
  }
  //Limit on the bottom of the displayable region
  else if(position > 441)
  {
    position = 441;
  }

  //Set the parameters for channel 1
  thumbnaildata->channel1enable        = scopesettings.channel1.enable;
  thumbnaildata->channel1traceposition = (uint8)(((position - 44) * 10000) / 42210);

  //Calculate and limit pointer position for channel 2
  position = 441 - scopesettings.channel2.traceposition;

  //Limit on the top of the displayable region
  if(position < 44)
  {
    position = 44;
  }
  //Limit on the bottom of the displayable region
  else if(position > 441)
  {
    position = 441;
  }

  //Set the parameters for channel 2
  thumbnaildata->channel2enable      = scopesettings.channel2.enable;
  thumbnaildata->channel2traceposition = (uint8)(((position - 44) * 10000) / 42210);

  //Calculate and limit pointer position for trigger level
  position = 441 - scopesettings.triggerverticalposition;

  //Limit on the top of the displayable region
  if(position < 44)
  {
    position = 44;
  }
  //Limit on the bottom of the displayable region
  else if(position > 441)
  {
    position = 441;
  }

  //Set trigger information vertical
  thumbnaildata->triggerverticalposition   = (uint8)(((position - 44) * 10000) / 42210);
  //Set trigger channel information (for color in thumbnail)
  thumbnaildata->triggerchannel = scopesettings.triggerchannel;
  
   //Set trigger information horizontal
  thumbnaildata->triggerhorizontalposition = (scopesettings.triggerhorizontalposition * 10000) / 42899;

  //Set the xy display mode
  thumbnaildata->xydisplaymode = scopesettings.xymodedisplay;
  
  //Set the long time base display mode
  thumbnaildata->long_mode = scopesettings.long_mode;

  //Set the display start and end x positions. Conversion to thumbnail x coordinates is dividing by 4,2899
  thumbnaildata->disp_xstart = (disp_xstart * 10000) / 42899;
  thumbnaildata->disp_xend   = (disp_xend * 10000) / 42899;

  //Check which display mode is active
  //v1.00v5: in roll mode (long time base) there are no trace points, so take the samples shown on screen straight from the
  //trace buffers. Screen x 4..726 holds one sample per pixel up to xpos, the part right of it is cleared at every new sweep
  //v1.00z0: a logger roll record (port) has its own thumbnail: the part shown on the screen
  if((scopesettings.xymodedisplay == 0) && scopesettings.long_mode && scope_roll_thumbnail(thumbnaildata))
  {
  }
  else if((scopesettings.xymodedisplay == 0) && (scopesettings.long_mode))
  {
    int32 t, x, idx, y, n = (int32)scopesettings.samplecount;

    thumbnaildata->disp_xstart = 3;
    thumbnaildata->disp_xend   = 3;

    for(t=3;t<=169;t++)
    {
      x = (t * 42899) / 10000;

      if(x < 4)   x = 4;
      if(x > 726) x = 726;

      //Stop at the last drawn pixel
      if(x >= (int32)scopesettings.xpos)
        break;

      thumbnaildata->disp_xend = t;

      idx = (int32)scopesettings.count - ((int32)scopesettings.xpos - x);

      while(idx < 0)
        idx += n;

      if(idx >= n)
        idx %= n;

      if(scopesettings.channel1.enable)
      {
        y = scope_get_y_sample(&scopesettings.channel1, idx);
        if(y < 47) y = 47;
        thumbnaildata->channel1data[t - 3] = (uint8)(((y - 47) * 10000) / 42210);
      }

      if(scopesettings.channel2.enable)
      {
        y = scope_get_y_sample(&scopesettings.channel2, idx);
        if(y < 47) y = 47;
        thumbnaildata->channel2data[t - 3] = (uint8)(((y - 47) * 10000) / 42210);
      }
    }
  }
  else if(scopesettings.xymodedisplay == 0)
  {
    //Normal mode so check on channel 1 being enabled
    if(scopesettings.channel1.enable)
    {
      //Process the trace points
      scope_thumbnail_set_trace_data(&scopesettings.channel1, thumbnaildata->channel1data);
    }

    //Check on channel 2 being enabled
    if(scopesettings.channel2.enable)
    {
      //Process the trace points
      scope_thumbnail_set_trace_data(&scopesettings.channel2, thumbnaildata->channel2data);
    }
  }
  else
  { //X-Y MODE
    //Use less samples to not overwrite the second buffer
#if 0 //v1.01k1: inside the record
    uint32 index = disp_trigger_index - 317;
    uint32 last = index + 728;
#endif
    uint32 index, last;     //v1.01k1

    scope_xy_window(317, 728, &index, &last);

    uint8 *buffer1 = thumbnaildata->channel1data;   
    uint8 *buffer2 = thumbnaildata->channel2data;
    
    //Copy and scale every 4th sample for this channel
    for(;index<last;index+=4)
    {
      //Adjust the samples to fit the thumbnail screen. Channel 1 is x, channel 2 is y
      *buffer1++ = (scope_get_x_sample(&scopesettings.channel1, index) * 10000) / 42210;
      *buffer2++ = ((scope_get_y_sample(&scopesettings.channel2, index) - 47) * 10000) / 42210;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_thumbnail_set_trace_data(PCHANNELSETTINGS settings, uint8 *buffer)
{
  int32  index;
  uint32 pattern;

  //Point to the first and second trace point for easy access
  PDISPLAYPOINTS ptr1 = &settings->tracepoints[0];
  PDISPLAYPOINTS ptr2 = &settings->tracepoints[1];

  //Process the points
  for(index=1;index<settings->noftracepoints;index++)
  {
    //FIll in the blanks between the given points
    scope_thumbnail_calculate_trace_data(ptr1->x, ptr1->y, ptr2->x, ptr2->y);

    //Select the next points
    ptr1++;
    ptr2++;
  }

  //Down sample the points in to the given buffer
  //This yields a max of 182 points, which is more then is displayed on the thumbnail screen
  for(index=disp_xstart,pattern=0;index<=disp_xend;index+=4,pattern++)
  {
    //Adjust the y point to fit the thumbnail screen. First trace y position on screen is 47. The available height on the thumbnail is 95 pixels so divide by 4,2210
    *buffer++ = (uint8)(((thumbnailtracedata[index] - 47) * 10000) / 42210);
     
    //Skip one more sample every third loop
    if(pattern == 2)
    {
      pattern = -1;
      index++;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_thumbnail_calculate_trace_data(int32 xstart, int32 ystart, int32 xend, int32 yend)
{
  register int32  x, dx;
  register int32  yacc;
  register int32  ystep;

  //Calculate delta x.
  dx = xend - xstart;

  //Calculate the y segment length
  ystep = ((yend - ystart) << 16) / dx;

  //Initialize the y accumulator for broken pixel accounting
  yacc = ystart << 16;

  //Set the start and end points
  thumbnailtracedata[xstart] = ystart;
  thumbnailtracedata[xend]   = yend;

  //Check if there are points in between
  if(dx > 2)
  {
    //Handle the in between x positions
    for(x=xstart+1;x<xend;x++)
    {
      //Calculate the y point of this segment
      yacc += ystep;

      //Set it in the buffer
      thumbnailtracedata[x] = yacc >> 16;
    }
  } else thumbnailtracedata[xstart+1] = yacc >> 16;
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_thumbnail_draw_pointer(uint32 xpos, uint32 ypos, uint32 direction, uint32 color)
{
  uint32 x1, y1, x2, y2, w, h;

  //Set the pointer color
  display_set_fg_color(color);

  //Setup the coordinates based on the direction
  switch(direction)
  {
    //Pointing to the right
    default:
    case THUMBNAIL_POINTER_RIGHT:
      x1 = xpos;
      y1 = ypos;
      x2 = x1 + 4;
      y2 = y1 + 1;
      w = 4;
      h = 3;
      break;

    //Pointing to the left
    case THUMBNAIL_POINTER_LEFT:
      x1 = xpos - 4;
      y1 = ypos;
      x2 = x1 - 1;
      y2 = y1 + 1;
      w = 4;
      h = 3;
      break;

    //Pointing down
    case THUMBNAIL_POINTER_DOWN:
      x1 = xpos;
      y1 = ypos;
      x2 = x1 + 1;
      y2 = y1 + 4;
      w = 3;
      h = 4;
      break;
  }

  //Draw the body
  display_fill_rect(x1, y1, w, h);

  //Draw the point
  display_fill_rect(x2, y2, 1, 1);
}

//----------------------------------------------------------------------------------------------------------------------------------

int32 scope_display_picture_item(void)
{
  //Display the new item
  if(scope_load_bitmap_data() == VIEW_BITMAP_LOAD_ERROR)
  {
    //Return on an error
    return(VIEW_BITMAP_LOAD_ERROR);
  }

  //And draw the bottom menu bar with a save of the background
  scope_setup_bottom_file_menu(VIEW_BOTTON_MENU_INIT);

  return(VIEW_BITMAP_LOAD_OK);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_selected_signs(void)
{
  uint32 index = 0;
  uint32 xpos = VIEW_ITEM_SELECTED_XSTART;
  uint32 ypos = VIEW_ITEM_SELECTED_YSTART;

  //Set the colors for displaying the selected sign. White sign on blue background
  display_set_fg_color(WHITE_COLOR);
  display_set_bg_color(BLUE_COLOR);

  //Can't have more selects than items on the page
  while(index < viewitemsonpage)
  {
    //Handle the current item based on its state
    switch(viewitemselected[index])
    {
      case VIEW_ITEM_SELECTED_NOT_DISPLAYED:
        if (viewavailableitems)   //Are there items to choose from?
            {
            //Make a copy of the screen under the selected sign location
            display_copy_rect_from_screen(xpos, ypos, 30, 30);

            //Display the selected sign
            display_copy_icon_use_colors(select_sign_icon, xpos, ypos, 30, 30);

            //Switch to displayed state
            viewitemselected[index] = VIEW_ITEM_SELECTED_DISPLAYED;
            }
        break;

      case VIEW_ITEM_NOT_SELECTED_DISPLAYED:
        //Restore the screen on the selected sign location
        display_copy_rect_to_screen(xpos, ypos, 30, 30);

        //Switch to not selected state
        viewitemselected[index] = VIEW_ITEM_NOT_SELECTED;
        break;
    }

    //Skip to next coordinates
    xpos += VIEW_ITEM_XNEXT;

    //Check if next row needs to be used
    if(xpos > VIEW_ITEM_XLAST)
    {
      //Reset x position to beginning of selected row
      xpos = VIEW_ITEM_SELECTED_XSTART;

      //Bump y position to next row
      ypos += VIEW_ITEM_YNEXT;
    }

    //Select next index
    index++;
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.01e6: SAVE WAVE / SAVE PICTURE show their result in the box of a longer action (decoder.c scope_busy_*): the
//title of that box while it is in use, 0 the old message
const char *scope_file_busy_title = 0;

static const char *file_msg_text(int32 msgid)
{
  switch(msgid)
  {
    case MESSAGE_SAVE_SUCCESSFUL:         return("File saved successfully");
    case MESSAGE_FILE_CREATE_FAILED:      return("Failed to create file");
    case MESSAGE_FILE_OPEN_FAILED:        return("Failed to open file");
    case MESSAGE_FILE_WRITE_FAILED:       return("Failed to write to file");
    case MESSAGE_FILE_READ_FAILED:        return("Failed to read from file");
    case MESSAGE_FILE_SEEK_FAILED:        return("Failed to seek in file");
    case MESSAGE_FILE_DELETE_FAILED:      return("Failed to delete file");
    case MESSAGE_DIRECTORY_CREATE_FAILED: return("Failed to create directory");
    case MESSAGE_FILE_SYSTEM_FAILED:      return("File system failure");
    case MESSAGE_THUMBNAIL_FILE_CORRUPT:  return("Corrupt thumbnail file");
    case MESSAGE_THUMBNAIL_FILE_FULL:     return("Thumbnail file is full");
    default:                              return("File error");
  }
}

void scope_display_file_status_message(int32 msgid, int32 alwayswait)
//void scope_display_file_status_message(int32 msgid, int32 index, int32 alwayswait)
{
  //v1.01e6: in the box of SAVE WAVE / SAVE PICTURE: "Saved <name>" green, an error red, with Close
  if(scope_file_busy_title)
  {
    char  t[64];
    const char *title = scope_file_busy_title;

    scope_file_busy_title = 0;
    display_save_screen_buffer();

    if(msgid == MESSAGE_SAVE_SUCCESSFUL)
    {
      my_strcpy(t, "Saved ");

#if 0 //v1.01i1: with the name of the file
      if(onoffRTC)
      {
        decodethumbnailfilename(viewthumbnaildata[0].filename);
        my_strcat(t, filenameRTC);
      }
      else
        my_strcat(t, viewthumbnaildata[0].filename);
#endif
      {
        char nm[64];

        display_set_font(&font_3);
        scope_file_show_name(nm, &viewthumbnaildata[0], viewtype, 600, 0);
        my_strcat(t, nm);
      }
    }
    else
      my_strcpy(t, (char *)file_msg_text(msgid));

    if(!scope_busy_is_open())
    {
      scope_busy_buffer(displaybuffer4);
      scope_busy_open(title, "", 0x0060A0FF);
    }

    //v1.01e7: Close only with Notification confirmation on (or when the caller wants it), else it goes by itself
    scope_busy_done_wait(t, (msgid == MESSAGE_SAVE_SUCCESSFUL) ? GREEN_COLOR : RED_COLOR, scopesettings.confirmationmode || alwayswait);
    display_restore_screen_buffer();
    return;
  }

  uint32 checkconfirmation = scopesettings.confirmationmode;
  char version_str[9];  // 8 hex char + '\0'
  
  //Set the thumbnails filename
  PTHUMBNAILDATA thumbnaildata;
  thumbnaildata = &viewthumbnaildata[viewcurrentindex];//0

  //Check if need to wait is requested
  if(alwayswait)
  {
    //If so override the setting
    checkconfirmation = 1;
  }

  //Need to save the screen buffer pointer and set it to the actual screen
  //When displaying trace data to avoid flickering data is drawn in a different screen buffer
  display_save_screen_buffer();

  //Save the screen rectangle where the message will be displayed
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(displaybuffertmp);//2
  display_copy_rect_from_screen(260, 210, 280, 60);

  //Draw the background in grey
  display_set_fg_color(0x00202020);
  display_fill_rounded_rect(260, 210, 279, 59, 3);//280 60

  //Draw the border in a lighter grey
  display_set_fg_color(0x00303030);
  display_draw_rounded_rect(260, 210, 279, 59, 3);//280 60

  //White color for text and use font_3
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_3);

  switch(msgid)
  {
    case MESSAGE_SAVE_SUCCESSFUL:
      thumbnaildata = &viewthumbnaildata[0];
      display_text(270, 220, "File saved successfully");

      //Don't wait for confirmation in case of success, unless requested
      checkconfirmation = alwayswait;
      break;

    case MESSAGE_FILE_CREATE_FAILED:
      thumbnaildata = &viewthumbnaildata[0];
      display_text(270, 220, "Failed to create file");
      break;

    case MESSAGE_FILE_OPEN_FAILED:
      display_text(270, 220, "Failed to open file");
      break;

    case MESSAGE_FILE_WRITE_FAILED:
      thumbnaildata = &viewthumbnaildata[0];
      display_text(270, 220, "Failed to write to file");
      break;

    case MESSAGE_FILE_READ_FAILED:
      display_text(270, 220, "Failed to read from file");
      break;

    case MESSAGE_FILE_SEEK_FAILED:
      display_text(270, 220, "Failed to seek in file");
      break;

    case MESSAGE_FILE_DELETE_FAILED:
      display_text(270, 220, "Failed to delete file");
      break;

    case MESSAGE_DIRECTORY_CREATE_FAILED:
      display_text(270, 220, "Failed to create directory");
      break;

    case MESSAGE_FILE_SYSTEM_FAILED:
      display_text(270, 220, "File system failure");
      break;

    case MESSAGE_THUMBNAIL_FILE_CORRUPT:
      display_text(270, 220, "Corrupt thumbnail file");
      break;

    case MESSAGE_THUMBNAIL_FILE_FULL:
      display_text(270, 220, "Thumbnail file is full");
      break;

    case MESSAGE_BMP_HEADER_MISMATCH:
      display_text(270, 220, "Bitmap header mismatch");
      break;
      
    case MESSAGE_WAV_VERSION_MISMATCH:
      display_text(270, 220, "Waveform file version mismatch");
      break;
      
    case MESSAGE_ERROR_VERSION_MISMATCH:
      //Show additional info of error
      display_text(290, 213, "Actual FW: ");  //270
      display_text(370, 213, VERSION_STRING);        //Show actual FW version information 
      display_text(430, 213, "Version: ");
      format_version_full(WAVEFORM_FILE_VERSION, version_str); 
      display_text(490, 213, version_str);          //Show actual file version information 
              
      display_text(270, 231, "Wave file FW: ");
      extract_version_string(viewfilesetupdata[2], viewfilesetupdata[3], version_str); 
      display_text(370, 231, version_str);          //Show wave file - FW version information 
      display_text(430, 231, "Version: ");
      format_version_full(viewfilesetupdata[1], version_str);      
      display_text(490, 231, version_str);          //Show wave file - file version information 
      break;
      
    case MESSAGE_WAV_CHECKSUM_ERROR:
      display_text(270, 220, "Waveform file checksum error");
      break;
      
    case MESSAGE_REF_BUFF_EMPTY_ERROR:
      display_text(270, 220, "REF buffer empty !!!");
      //timer0_delay(2000); // Wait 3 sec
      break;
  }

  //Display the file name in question
  if(onoffRTC) //if RTCon view rtc info
    {
      decodethumbnailfilename(thumbnaildata->filename);
      display_text(270, 248, filenameRTC);//270 245
    }
    else display_text(270, 248, thumbnaildata->filename);

  //Maybe wait for touch to continue in case of an error message
  if(checkconfirmation)
  {
    //wait for touch
    while(1)
    {
      //Read the touch panel status
      tp_i2c_read_status();

      //Check if the panel is touched
      if(havetouch)
      {
        //Done so quit the loop
        break;
      }
    }

    //Need to wait for touch to release before returning
    tp_i2c_wait_for_touch_release();
  }
  else
  {
    //Wait for half a second
    timer0_delay(700);//500
  }

  //Restore the original screen
  display_set_source_buffer(displaybuffertmp);//2
  display_copy_rect_to_screen(260, 210, 280, 60);

  //Need to restore the screen buffer pointer
  display_restore_screen_buffer();
}

//----------------------------------------------------------------------------------------------------------------------------------
// Configuration data functions
//----------------------------------------------------------------------------------------------------------------------------------

void scope_load_configuration_data(void)
{
#if 0
  //Get the settings data form the flash memory
  //sys_spi_flash_read(0x001FD000, (uint8 *)settingsworkbuffer, sizeof(settingsworkbuffer));
#else
  //Load the settings data from its sector on the SD card
  if(sd_card_read(SETTINGS_SECTOR, 1, (uint8 *)settingsworkbuffer) != SD_OK)
  {
    settingsworkbuffer[2] = 0;
    settingsworkbuffer[3] = 0;
  }
#endif

  //Restore the settings from the loaded data
  scope_restore_config_data();

  //v1.01d0: the decoder settings from their own sector 711 (defaults when it is empty or not valid)
  scope_dec_settings_load();

  //Set the FPGA commands for channel 1
  scopesettings.channel1.enablecommand     = 0x02;    //not use ?
  scopesettings.channel1.couplingcommand   = 0x34;
  scopesettings.channel1.voltperdivcommand = 0x33;
  scopesettings.channel1.offsetcommand     = 0x32;
  scopesettings.channel1.adc1command       = 0x20;
  scopesettings.channel1.adc2command       = 0x21;
  scopesettings.channel1.averagecommand    = 0x24;
  

  //Set the menu and button data for channel 1
  scopesettings.channel1.color        = CHANNEL1_COLOR;
  scopesettings.channel1.buttonxpos   = CH1_BUTTON_XPOS;
  scopesettings.channel1.menuxpos     = CH1_MENU_XPOS;
  scopesettings.channel1.voltdivypos  = CH1_VOLT_DIV_MENU_YPOS;
  scopesettings.channel1.touchedcolor = CH1_TOUCHED_COLOR;
  scopesettings.channel1.buttontext   = "CH1";

  //Set the trace and display buffer pointers for channel 1
  scopesettings.channel1.tracebuffer      = (uint8 *)channel1tracebuffer;
  scopesettings.channel1.tracepoints      = channel1pointsbuffer;

  //Set the FPGA commands for channel 2
  scopesettings.channel2.enablecommand     = 0x03;    //not use ?
  scopesettings.channel2.couplingcommand   = 0x37;
  scopesettings.channel2.voltperdivcommand = 0x36;
  scopesettings.channel2.offsetcommand     = 0x35;
  scopesettings.channel2.adc1command       = 0x22;
  scopesettings.channel2.adc2command       = 0x23;
  scopesettings.channel2.averagecommand    = 0x26;

  //Set the menu and button data for channel 2
  scopesettings.channel2.color        = CHANNEL2_COLOR;
  scopesettings.channel2.buttonxpos   = CH2_BUTTON_XPOS;
  scopesettings.channel2.menuxpos     = CH2_MENU_XPOS;
  scopesettings.channel2.voltdivypos  = CH2_VOLT_DIV_MENU_YPOS;
  scopesettings.channel2.touchedcolor = CH2_TOUCHED_COLOR;
  scopesettings.channel2.buttontext   = "CH2";

  //Set the trace and display buffer pointers for channel 2
  scopesettings.channel2.tracebuffer      = (uint8 *)channel2tracebuffer;
  scopesettings.channel2.tracepoints      = channel2pointsbuffer; 
  
  //Set the color for ref trace
  scopesettings.ch_ref1.color = REF1_COLOR;
  scopesettings.ch_ref2.color = REF2_COLOR;
  scopesettings.ch_ref3.color = REF3_COLOR;
  scopesettings.ch_ref4.color = REF4_COLOR;
  scopesettings.ch_ref5.color = REF5_COLOR;
  scopesettings.ch_ref6.color = REF6_COLOR;
  scopesettings.ch_ref7.color = REF7_COLOR;
  scopesettings.ch_ref8.color = REF8_COLOR;
  
  //Set the trace and display buffer pointers for REF1-4
  scopesettings.ch_ref1.tracebuffer = (uint8 *)ref1_tracebuffer;
  scopesettings.ch_ref2.tracebuffer = (uint8 *)ref2_tracebuffer;
  scopesettings.ch_ref3.tracebuffer = (uint8 *)ref3_tracebuffer;
  scopesettings.ch_ref4.tracebuffer = (uint8 *)ref4_tracebuffer;
  scopesettings.ch_ref5.tracebuffer = (uint8 *)ref5_tracebuffer;
  scopesettings.ch_ref6.tracebuffer = (uint8 *)ref6_tracebuffer;
  scopesettings.ch_ref7.tracebuffer = (uint8 *)ref7_tracebuffer;
  scopesettings.ch_ref8.tracebuffer = (uint8 *)ref8_tracebuffer;
  
  scopesettings.ch_ref1.tracepoints = ref1pointsbuffer;
  scopesettings.ch_ref2.tracepoints = ref2pointsbuffer;
  scopesettings.ch_ref3.tracepoints = ref3pointsbuffer;
  scopesettings.ch_ref4.tracepoints = ref4pointsbuffer;
  scopesettings.ch_ref5.tracepoints = ref5pointsbuffer;
  scopesettings.ch_ref6.tracepoints = ref6pointsbuffer;
  scopesettings.ch_ref7.tracepoints = ref7pointsbuffer;
  scopesettings.ch_ref8.tracepoints = ref8pointsbuffer;
  
  if(scopesettings.ref_on_startup == 0)
  {
    scopesettings.ch_ref1.traceposition = 225;
    scopesettings.ch_ref2.traceposition = 265;
    scopesettings.ch_ref3.traceposition = 305;
    scopesettings.ch_ref4.traceposition = 345;
    
    scopesettings.ch_ref5.traceposition =  25;//145;//25;
    scopesettings.ch_ref6.traceposition =  65;//105;//50;
    scopesettings.ch_ref7.traceposition = 105;//65;//100;
    scopesettings.ch_ref8.traceposition = 145;//25;//150;
  }
  
  //Set the trace buffer pointers for math functions
  scopesettings.math_tracebuffer = (uint8 *)math_channel_tracebuffer;
          
  //Switch to RUN
  scopesettings.runstate = 1;
  //Ready for start new sample
  scopesettings.display_data_done = 1;
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.00z4: a roll record length from the settings, anything else than a Memory choice is the default
uint16 scope_roll_memory_valid(uint32 n)
{
  if((n == 3000) || (n == 6000) || (n == 9000) || (n == 12000) || (n == 16000))
    return((uint16)n);

  return(ROLL_MEMORY_DEFAULT);
}

//v1.00z4: with Start in last view on, the spectrum or the frequency response view the device was switched off in
//comes back after the start (as from the main menu)
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01i7: \firmware Atlan & PECO\scope_files.txt: the folders and files the scope makes or reads on the SD card, for
//"Clean SD card" of the updater (v0.05h). Written at the start only when its first line is not this version.
//  # scope <version>           first line
//  D \<folder>\ user|system    folder used by the scope (everything in it is kept)
//  F \<file> user|system       file used by the scope
//  O \<path>                   old, no longer used (folder with \ at the end, * matches any characters)

#if 0 //v1.01i8: + need (folders the scope does not fill itself: copy them from the project) and the sub folders of chips
static const char scope_files_list[] =
  "# scope " VERSION_STRING "\r\n"
  "D \\waveforms\\ user\r\n"
  "D \\pic_scope\\ user\r\n"
  "D \\refforms\\ user\r\n"
  "D \\ref_scope\\ user\r\n"
  "D \\ref_roll\\ user\r\n"
  "D \\spectrum\\ user\r\n"
  "D \\ref_spec\\ user\r\n"
  "D \\pic_spec\\ user\r\n"
  "D \\bode\\ user\r\n"
  "D \\ref_bode\\ user\r\n"
  "D \\pic_bode\\ user\r\n"
  "D \\chips\\ system\r\n"
  "D \\ir_remotes\\ user\r\n"
  "D \\ir_export\\ user\r\n"
  "D \\ir_import\\ user\r\n"
  "D \\protocol_log\\ user\r\n"
  "D \\picture\\ user\r\n"
  "D \\generators\\ system\r\n"
  "D \\gen_log\\ user\r\n"
  "D \\export\\ user\r\n"
  "D \\cal_log\\ user\r\n"
  "F \\cal_log.txt user\r\n"
  "F \\egg_log.txt user\r\n"
  "F \\scope.bmp system\r\n"
  "O \\pictures\\\r\n"
  "O \\i2c_chips\\\r\n"
  "O \\ow_chips\\\r\n"
  "O \\spi_chips\\\r\n"
  "O \\decoder\\\r\n"
  "O \\cal_log_old_*.txt\r\n";

#endif
//v1.01i8: "need" after user|system: the folder must have files the scope does not make itself (copied from the project
//folders fnirsi_1013d_scope\chips, \generators, \ir_remotes); the updater (Check SD card) says when it is empty or missing
static const char scope_files_list[] =
  "# scope " VERSION_STRING "\r\n"
  "D \\waveforms\\ user\r\n"
  "D \\pic_scope\\ user\r\n"
  "D \\refforms\\ user\r\n"
  "D \\ref_scope\\ user\r\n"
  "D \\ref_roll\\ user\r\n"
  "D \\spectrum\\ user\r\n"
  "D \\ref_spec\\ user\r\n"
  "D \\pic_spec\\ user\r\n"
  "D \\bode\\ user\r\n"
  "D \\ref_bode\\ user\r\n"
  "D \\pic_bode\\ user\r\n"
  "D \\chips\\ system need\r\n"
  "D \\chips\\i2c\\ system need\r\n"
  "D \\chips\\ow\\ system need\r\n"
  "D \\chips\\spi\\ system need\r\n"
  "D \\chips\\lin\\ system need\r\n"
  "D \\chips\\can\\ system need\r\n"
  "D \\chips\\dmx\\ system need\r\n"
  "D \\chips\\ir\\ system need\r\n"
  "D \\chips\\ir\\protocols\\ system need\r\n"
  "D \\ir_remotes\\ user need\r\n"
  "D \\ir_export\\ user\r\n"
  "D \\ir_import\\ user\r\n"
  "D \\protocol_log\\ user\r\n"
  "D \\picture\\ user\r\n"
  "D \\generators\\ system need\r\n"
  "D \\gen_log\\ user\r\n"
#if 0 //v1.01l1: long names (Dusan), the old ones as O (the LA page renames them)
  "D \\logic\\ system need\r\n"     //v1.01i9: fx2lafw-*.fw for the logic analyzer (from sigrok-firmware-fx2lafw)
  "D \\logic_log\\ user\r\n"     //v1.01j0: logs of the logic analyzer page
  "D \\logic_rec\\ user\r\n"     //v1.01j4: records of the logic analyzer (.sr)
#endif
  "D \\logic_analyzer\\ system need\r\n"     //v1.01l1: fx2lafw-*.fw and analyzers.txt for the logic analyzer
  "D \\logic_analyzer_log\\ user\r\n"     //v1.01l1: logs of the logic analyzer page
  "D \\logic_analyzer_rec\\ user\r\n"     //v1.01l1: records of the logic analyzer (.sr)
  "D \\export\\ user\r\n"
  "D \\cal_log\\ user\r\n"
  "F \\cal_log.txt user\r\n"
  "F \\egg_log.txt user\r\n"
  "F \\scope.bmp system\r\n"
  "O \\pictures\\\r\n"
  "O \\i2c_chips\\\r\n"
  "O \\ow_chips\\\r\n"
  "O \\spi_chips\\\r\n"
  "O \\decoder\\\r\n"
  "O \\cal_log_old_*.txt\r\n"
  "O \\logic\\\r\n"     //v1.01l1: now \\logic_analyzer
  "O \\logic_log\\\r\n"
  "O \\logic_rec\\\r\n";

void scope_write_files_list(void)
{
  FIL    f;
  UINT   n;
  char   b[32];
  uint32 k, len;
  const char *path = "\\firmware Atlan & PECO\\scope_files.txt";

  //The first line already of this version: nothing to do
  for(len = 0; scope_files_list[len] != '\r'; len++);

  if(f_open(&f, path, FA_READ) == FR_OK)
  {
    if((f_read(&f, b, sizeof(b), &n) == FR_OK) && (n >= len))
    {
      for(k = 0; (k < len) && (b[k] == scope_files_list[k]); k++);

      if(k == len)
      {
        f_close(&f);
        return;
      }
    }

    f_close(&f);
  }

  f_mkdir("\\firmware Atlan & PECO");

  for(len = 0; scope_files_list[len]; len++);

  if(f_open(&f, path, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK)
  {
    f_write(&f, scope_files_list, len, &n);
    f_close(&f);
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_start_last_view(void)
{
  if(!scopesettings.startlastview)
    return;

  if((scopesettings.lastview == LAST_VIEW_SPECTRUM) && MM_SPECTRUM_AVAILABLE)
    spectrum_set_active(1);
  else if((scopesettings.lastview == LAST_VIEW_BODE) && MM_BODE_AVAILABLE)
    bode_set_active(1);
  else
    return;

  scope_setup_right_control_menu();
}

//v1.00z4: power off. The settings sector gets the scope's own settings: in the waveform viewer the ones saved on its
//entry (the viewer loads the file's settings), in the spectrum or the frequency response view the ones saved on the
//view's entry (the views change time base, V/div, trigger). Only RAM is changed, the device goes off after this.
void scope_save_configuration_on_power_off(void)
{
  if(viewactive != VIEW_NOT_ACTIVE)
  {
    if(viewtype == VIEW_TYPE_WAVEFORM)
    {
      scope_restore_setup(&savedscopesettings1);
      scope_wave_samples_restore();     //v1.01k0: the live record length into the settings sector
    }

    scopesettings.waveviewmode = 0;
  }

  bode_settings_for_save();
  spectrum_settings_for_save();

  scope_save_configuration_data();
}

void scope_save_configuration_data(void)
{
  //Save the settings for writing to the flash
  scope_save_config_data();

#if 0
  //Write it to the flash
  //sys_spi_flash_write(0x001FD000, (uint8 *)settingsworkbuffer, sizeof(settingsworkbuffer));
#else
  //Write the data to its sector on the SD card
  sd_card_write(SETTINGS_SECTOR, 1, (uint8 *)settingsworkbuffer);
#endif

  //v1.01d0: and the decoder settings to sector 711 (only after they were loaded at the start)
  scope_dec_settings_save();
}

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------

//v1.01f1: the hand tuned DC shift values of a channel within the ranges of the calibration menu, else the defaults
static void scope_dc_shift_sanity(PCHANNELSETTINGS s)
{
  if((s->dc_shift_center < 100) || (s->dc_shift_center > 200)) s->dc_shift_center = 174;
  if((s->dc_shift_size   < 150) || (s->dc_shift_size   > 250)) s->dc_shift_size   = 220;
  if((s->dc_shift_value  < 300) || (s->dc_shift_value  > 450)) s->dc_shift_value  = 385;
}

void scope_load_input_calibration_data(void)
{
    uint16 buffer[256];
    uint32 index;
    uint32  checksum = 0;
    uint16 *ptr;
    uint32 *ptr32;
    uint32 sd_ok = 1;     //v1.01d3
    
    //Load the settings data from its sector on the SD card
    if(sd_card_read(INPUT_CALIBRATION_SECTOR, 1, (uint8 *)buffer) != SD_OK)
    {
    //Clear buffer
    memset(buffer, 0, sizeof(buffer));
    buffer[0] = 0xFFFF;                 //load default data
    buffer[1] = 0;
    sd_ok = 0;
    }
    
    //Calculate a checksum over the loaded data
    for(index=8;index<60;index++) 
        {
        checksum += buffer[index];
        timer0_delay(1);    //So that FOR is not canceled during C translation
        }
  
    //Check if the checksum is a match as well as the version number
    if(((buffer[0] == (checksum >> 16))&&(buffer[1] == (checksum & 0xFFFF))&&(buffer[0]<0xFFFF)&&(buffer[0]>0))||(reload_cal_data == 1))
    {       
        //Point to the calibration settings
        ptr = &settingsworkbuffer[CALIBRATION_SETTING_OFFSET];

        //Restore the working set values from the saved values
        for(index=0;index<6;index++,ptr++)
        {
            //Copy the data for both channels
            scopesettings.channel1.dc_calibration_offset[index] = ptr[0];
            scopesettings.channel2.dc_calibration_offset[index] = ptr[6];
        }

        //The last entry is a copy of the fore last value
        scopesettings.channel1.dc_calibration_offset[6] = scopesettings.channel1.dc_calibration_offset[5];
        scopesettings.channel2.dc_calibration_offset[6] = scopesettings.channel2.dc_calibration_offset[5];
    
        //Point to the calibration settings
        ptr = &settingsworkbuffer[CALIBRATION_SETTING_OFFSET_C];

        //Restore the ADC compensation values
        scopesettings.channel1.adc1compensation = *ptr++;
        scopesettings.channel1.adc2compensation = *ptr++;
        scopesettings.channel2.adc1compensation = *ptr++;
        scopesettings.channel2.adc2compensation = *ptr++; 
         
        //Point to the input calibration settings
        ptr32 = (uint32*)&buffer[INPUT_CALIBRATION_SETTING_OFFSET];
    
        //Restore the Input calibration values from the saved values
        for(index=0;index<7;index++,ptr32++)
        {
            //Copy the data for both channels
            scopesettings.channel1.input_calibration[index] = ptr32[0];
            scopesettings.channel2.input_calibration[index] = ptr32[8];
        }
        
    //Point to the DC shift calibration settings        12
    ptr32 = (uint32*)&buffer[DC_SHIFT_SETTING_OFFSET];//40
    
    scopesettings.channel1.dc_shift_center = ptr32[0];
    scopesettings.channel1.dc_shift_size   = ptr32[1];
    scopesettings.channel1.dc_shift_value  = ptr32[2];
    
    scopesettings.channel2.dc_shift_center = ptr32[4];
    scopesettings.channel2.dc_shift_size   = ptr32[5];
    scopesettings.channel2.dc_shift_value  = ptr32[6];

    //v1.01f1: values outside the ranges the menu allows (an older or forced sector, 0 divides by zero) -> defaults
    scope_dc_shift_sanity(&scopesettings.channel1);
    scope_dc_shift_sanity(&scopesettings.channel2);
    
    }
    else
    {   
        //Set default channel calibration values
        for(index=0;index<7;index++)
            {
            //Set FPGA center level
            scopesettings.channel1.dc_calibration_offset[index] = 860;//750
            scopesettings.channel2.dc_calibration_offset[index] = 860;//750
            }
  
        //Set default ADC compensation values
        scopesettings.channel1.adc1compensation = 0;
        scopesettings.channel1.adc2compensation = 0;
        scopesettings.channel2.adc1compensation = 0;
        scopesettings.channel2.adc2compensation = 0; 
        
        //Set default channel Input calibration values
        for(index=0;index<7;index++)
            {
            //Set default Input calibration values
            scopesettings.channel1.input_calibration[index] = signal_adjusters[index];
            scopesettings.channel2.input_calibration[index] = signal_adjusters[index];
            }
        
        scopesettings.channel1.dc_shift_center = 174;
        scopesettings.channel1.dc_shift_size   = 220;
        scopesettings.channel1.dc_shift_value  = 385;
    
        scopesettings.channel2.dc_shift_center = 174;
        scopesettings.channel2.dc_shift_size   = 220;
        scopesettings.channel2.dc_shift_value  = 385;
    
        calibrationfail = 1;    //Ready to input calibration
    }

    //v1.01d3: the ADC core calibration block. Valid: its centres are the ones the zeros belong to (they win over the
    //settings sector, which may hold older ones)
    if(sd_ok && acal_unpack(buffer))
    {
        for(index=0;index<ACAL_RANGES;index++)
        {
            scopesettings.channel1.dc_calibration_offset[index] = acal.pwm[0][index];
            scopesettings.channel2.dc_calibration_offset[index] = acal.pwm[1][index];
        }

        scopesettings.channel1.dc_calibration_offset[6] = scopesettings.channel1.dc_calibration_offset[5];
        scopesettings.channel2.dc_calibration_offset[6] = scopesettings.channel2.dc_calibration_offset[5];
    }
    else
    {
        memset(&acal, 0, sizeof(acal));
        acal_invalidate_tables();
    }
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_save_input_calibration_data(void)
{
    uint16 buffer[256];
    uint32 index;
    uint32  checksum = 0;
    uint32 *ptr32;  
    
    //Clear buffer
    memset(buffer, 0x00, sizeof(buffer));
    
    //Point to the Input calibration settings                   28
    ptr32 = (uint32*)&buffer[INPUT_CALIBRATION_SETTING_OFFSET];//8
  
    for(index=0;index<7;index++,ptr32++)
        {
        //Copy the data for both channels
        ptr32[0] = scopesettings.channel1.input_calibration[index];
        ptr32[8] = scopesettings.channel2.input_calibration[index];
        }
    
    //Point to the DC shift calibration settings        12
    ptr32 = (uint32*)&buffer[DC_SHIFT_SETTING_OFFSET];//40
    
    ptr32[0] = scopesettings.channel1.dc_shift_center;
    ptr32[1] = scopesettings.channel1.dc_shift_size;
    ptr32[2] = scopesettings.channel1.dc_shift_value;
    
    ptr32[4] = scopesettings.channel2.dc_shift_center;
    ptr32[5] = scopesettings.channel2.dc_shift_size;
    ptr32[6] = scopesettings.channel2.dc_shift_value;

     //Calculate a checksum over the settings data
    for(index=8;index<60;index++)   //40
    {
      checksum += buffer[index];
      timer0_delay(1);    //So that FOR is not canceled during C translation
    }
      
    //Save the checksum
    buffer[0] = checksum >> 16;
    buffer[1] = checksum;

    //v1.01d3: the ADC core calibration block (outside the checksummed words) is kept
    acal_pack(buffer);

    //Write the data to its sector on the SD card
    sd_card_write(INPUT_CALIBRATION_SECTOR, 1, (uint8 *)buffer);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_reset_config_data(void)
{
  //uint32 index;
  volatile uint8 *ptr = STARTUP_CONFIG_ADDRESS;     //for save and load boot menu settings

  //v1.01f2: no DC offset kept for AC coupling
  scope_dc_saved_ok[0] = 0;
  scope_dc_saved_ok[1] = 0;

  
  //Load a default configuration in case of settings in flash being corrupted
   
  //Enable channel 1, ac coupling, 1x magnification, 50V/div, fft disabled and trace line in top part of the screen
  scopesettings.channel1.enable            = 1;
  scopesettings.channel1.coupling          = 1; //1-AC
  scopesettings.channel1.magnification     = 1; //1-1x
  scopesettings.channel1.V_A               = 0; //0-Volt
  scopesettings.channel1.displayvoltperdiv = 0;
  scopesettings.channel1.samplevoltperdiv  = 0;
  scopesettings.channel1.fftenable         = 0;
  scopesettings.channel1.traceposition     = 300;
  scopesettings.channel1.triggerverticalposition = 300;
  scopesettings.channel1.dcoffset = 0;
  scopesettings.channel1.invert = 0;            //1-invert channel

  //Enable channel 2, ac coupling, 1x magnification, 50V/div, fft disabled and trace line in bottom part of the screen
  scopesettings.channel2.enable            = 1;
  scopesettings.channel2.coupling          = 1; //1-AC
  scopesettings.channel2.magnification     = 1; //1-1x
  scopesettings.channel2.V_A               = 0; //0-Volt
  scopesettings.channel2.displayvoltperdiv = 0;
  scopesettings.channel2.samplevoltperdiv  = 0;
  scopesettings.channel2.fftenable         = 0;
  scopesettings.channel2.traceposition     = 100;
  scopesettings.channel2.triggerverticalposition = 100;
  scopesettings.channel2.dcoffset = 0;
  scopesettings.channel2.invert = 0;            //1-invert channel

  //Set trigger mode to auto, trigger edge to rising, trigger channel to channel 1, trigger position and trigger screen offset to center of the screen
  scopesettings.triggermode     = 0;
  scopesettings.triggeredge     = 0;
  scopesettings.triggerchannel  = 0;
  scopesettings.triggerhorizontalposition = 357;    //int32
  scopesettings.triggerverticalposition   = 300;


  //Set move speed to fast
  scopesettings.movespeed = 0;

  //Set time base to 200uS/div
  scopesettings.timeperdiv = 20;//9+11 12+11

  //Set the related acquisition speed which is 500KSa/s
  scopesettings.samplerate = 8;//9 16 5+11

  //Select CH1 is source1 & CH2 is source2
  scopesettings.source1_measures = 0;
  scopesettings.source2_measures = 0;
    
  //Enable some default measurements
  scopesettings.hide_values_CH1 = 0;
  scopesettings.hide_values_CH2 = 0;

  //Turn time cursor off and set some default positions
  scopesettings.timecursorsenable   = 0;
  scopesettings.timecursor1position = 183;
  scopesettings.timecursor2position = 547;

  //Turn volt cursor of and set some default positions
  scopesettings.voltcursorsenable   = 0;
  scopesettings.voltcursor1position = 167;
  scopesettings.voltcursor2position = 328;
  //Turn together move cursors
  scopesettings.lockcursors         = 1;   //Lock move cursors
  scopesettings.transparentmeasures = 0;   //v1.00s4: measurement tiles with a filled background
  scopesettings.csvexport           = 0;   //v1.00v3: no CSV files
  scopesettings.thicktrace          = 0;   //v1.00w5: 1 pixel traces
  scopesettings.persistence         = 0;   //v1.00w6: no persistence
  scopesettings.trigposmin          = TRIG_POS_MIN_DEFAULT;   //v1.00x9
  scopesettings.trigposmax          = TRIG_POS_MAX_DEFAULT;   //v1.00x9
  scopesettings.trighyst            = 4;                      //v1.00x9: no hysteresis
  scopesettings.bodehint_off        = 0;                      //v1.00y6: hint shown
  scopesettings.autosinx_off        = 0;                      //v1.01d5: Auto draws Sin x when zoomed in
  trig_inv_screen                   = 0;                      //v1.01h9: inverted trigger channel: the edge of the input
  trig_keep_volts                   = 0;                      //v1.01i1: V/div keeps the trigger position (pixels)
  save_ask_name                     = 0;                      //v1.01i1
  ref_show_name                     = 0;                      //v1.01i1
  hmove_bar_only                    = 1;                      //v1.01i5: on by default (left / right only by the bar)
  scopesettings.startpic_off        = 0;                      //v1.01f6: startup picture shown
  scopesettings.tapvdiv_off         = 0;                      //v1.00y6: tap V/div on
  scopesettings.rollmemory          = ROLL_MEMORY_DEFAULT;    //v1.00z4: roll record 3000
  scopesettings.startlastview       = 0;                      //v1.00z4: start in the scope
  scopesettings.lastview            = LAST_VIEW_SCOPE;

  //Set right menu to normal state
  scopesettings.rightmenustate = 0;

  //Set screen brightness to 20, grid brightness to 25, grid enable, always 50% trigger off, x-y display mode off and confirmation mode disabled
  scopesettings.screenbrightness = 20;
  scopesettings.gridbrightness   = 25;
  scopesettings.gridenable       = 1;  
  scopesettings.alwaystrigger50  = 0;
  scopesettings.xymodedisplay    = 0;
  scopesettings.confirmationmode = 0;
  scopesettings.long_mode        = 0;   //Set the sort time base display mode 
  scopesettings.average_mode     = 0;   //No average displayed data
  scopesettings.ACQ_trace        = 0;   //Linear trace
  scopesettings.new_autosetup    = 1;   //New auto setup
  scopesettings.maxlight         = 0;   //Max light disable
  scopesettings.ref1             = 0;   //ref1 waveform disable
  scopesettings.ref2             = 0;   //ref2 waveform disable
  scopesettings.ref3             = 0;   //ref3 waveform disable
  scopesettings.ref4             = 0;   //ref4 waveform disable
  scopesettings.ref5             = 0;   //ref5 waveform disable
  scopesettings.ref6             = 0;   //ref6 waveform disable
  scopesettings.ref7             = 0;   //ref7 waveform disable
  scopesettings.ref8             = 0;   //ref8 waveform disable
  scopesettings.ref_on_startup   = 0;   //DISABLE reference waveforms on start
  
  //----------------------------------------------------------------------------
  
  fpgasettings.gen_enable       = 1;    //1 is enable
  fpgasettings.gen_wave_select  = 0;    //0-square, 1-sine, 2-triangle
  fpgasettings.gen_freq         = 1000; //1kHz                      //int32 !!!
  fpgasettings.gen_duty         = 50;   //50%
  fpgasettings.gen_ampl         = 3280; //3.280V
  fpgasettings.gen_offset       = 350;  //350mV
  fpgasettings.gen_phase        = 0;    //0                      


  fpgasettings.totalsamples           = 3000; //Set max samples in FPGA (1500*2)
  //scopesettings.set_memory_deep       = 1;    //1-3000, 2-6000, 3-9000, 4-12000, 5-15000
  fpgasettings.settriggerpoint        = 1500; //Set start triger point in FPGA (750*2)
  scopesettings.trigger_position_mem  = 2;    //1 = 500 (min), 2=50%, 3 = totalsamples - 500 (max)
  fpgasettings.en_holdoff_trigger     = 0;    //0-holdoff disable
  fpgasettings.value_holdoff_trigger  = 1000; //1000 is 1sec
  fpgasettings.holdoff_ticks          = 200000; //v1.00x5: 1 ms in 5 ns clocks

  
  //----------------------------------------------------------------------------
  
  //triggerlong = 0;
  //trigger50 = 0;      //Clear flag for channel settings 50% button
  onoffRTC    = 0;      //0-RTC Off
  USB_CH340   = 0;      //0-USB like MAss storage
  dev_mode    = 0;      //1-dev mode active
  tag_in_BMP  = 1;      //1-add a tag to BMP (RTC stamp or file name)
  usb_photo_format = 0; //v1.01k1: USB photo as BMP
  
  channelA = 0;       //ch1 to channel A math function
  channelB = 1;       //ch2 to channel B math function
  
  
  
  //----------------------------------------------------------------------------
  ptr[0] = 4;  //PECO + menu //value for default start firmware (0-pepco,1-fnirsi, 2-FEL, <3 skip menu)
  //SAVE the display configuration sector from DRAM to SDcart   //save boot menu and default start
  sd_card_write(DISPLAY_CONFIG_SECTOR, 1, (uint8 *)0x81BFFC00);
  
  //----------------------------------------------------------------------------
  //Load input calibration value 
  scope_load_input_calibration_data();
  //----------------------------------------------------------------------------  
  restore = 1;      //Flag - view restore text in display
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_save_config_data(void)
{
  uint32  channel;
  uint32  index;
  uint32  checksum = 0;
  uint16 *ptr;

  //Set a version number for checking if the settings match the current firmware
  settingsworkbuffer[2] = SETTING_SECTOR_VERSION_HIGH;
  settingsworkbuffer[3] = SETTING_SECTOR_VERSION_LOW;
  
//================================================================  
  //Point to the channel 1 settings                 11
  ptr = &settingsworkbuffer[CHANNEL1_SETTING_OFFSET];
  
  //Save the channel 1 settings
  *ptr++ = scopesettings.channel1.enable;
  *ptr++ = scopesettings.channel1.coupling;
  *ptr++ = scopesettings.channel1.magnification;
  *ptr++ = scopesettings.channel1.V_A;
  *ptr++ = scopesettings.channel1.displayvoltperdiv;
  *ptr++ = scopesettings.channel1.samplevoltperdiv;
  *ptr++ = scopesettings.channel1.fftenable;
  *ptr++ = scopesettings.channel1.traceposition;
  *ptr++ = scopesettings.channel1.triggerverticalposition;
  *ptr++ = scopesettings.channel1.dcoffset;
  *ptr++ = scopesettings.channel1.invert;          

//================================================================
  //Point to the channel 2 settings                 11
  ptr = &settingsworkbuffer[CHANNEL2_SETTING_OFFSET];
  
  //Save the channel 2 settings
  *ptr++ = scopesettings.channel2.enable;
  *ptr++ = scopesettings.channel2.coupling;
  *ptr++ = scopesettings.channel2.magnification;
  *ptr++ = scopesettings.channel2.V_A;
  *ptr++ = scopesettings.channel2.displayvoltperdiv;
  *ptr++ = scopesettings.channel2.samplevoltperdiv;
  *ptr++ = scopesettings.channel2.fftenable;
  *ptr++ = scopesettings.channel2.traceposition;
  *ptr++ = scopesettings.channel2.triggerverticalposition;
  *ptr++ = scopesettings.channel2.dcoffset;
  *ptr++ = scopesettings.channel2.invert;            

//================================================================
  //Point to the trigger settings                   10
  ptr = &settingsworkbuffer[TRIGGER_SETTING_OFFSET];
  
  //Save trigger settings
  *ptr++ = scopesettings.timeperdiv;
  *ptr++ = scopesettings.samplerate;
  *ptr++ = scopesettings.triggermode;
  *ptr++ = scopesettings.triggeredge;
  *ptr++ = scopesettings.triggerchannel;
  *ptr++ = scopesettings.triggerlevel;
  *ptr++ = scopesettings.triggerhorizontalposition>>16;         //int32 !!!
  *ptr++ = scopesettings.triggerhorizontalposition & 0xFFFF;    //int32 !!!
  *ptr++ = scopesettings.triggerverticalposition;
  *ptr++ = scopesettings.trigger_position_mem;
  
//================================================================
  //Point to the other settings                     28
  ptr = &settingsworkbuffer[OTHER_SETTING_OFFSET];
  
  //Save the other settings
  *ptr++ = scopesettings.movespeed;
  *ptr++ = scopesettings.rightmenustate;
  *ptr++ = scopesettings.confirmationmode;
  *ptr++ = scopesettings.screenbrightness;
  *ptr++ = scopesettings.gridbrightness;
  *ptr++ = scopesettings.alwaystrigger50;
  *ptr++ = scopesettings.xymodedisplay;
  *ptr++ = scopesettings.long_mode;
  *ptr++ = scopesettings.average_mode;
  *ptr++ = scopesettings.ACQ_trace;
  *ptr++ = scopesettings.new_autosetup;
  *ptr++ = scopesettings.maxlight;
  *ptr++ = scope_refset_get(0, 0);     //v1.00z7: the normal set (scopesettings.ref1 when it is in use)     
  *ptr++ = scope_refset_get(0, 1);     //v1.00z7: the normal set (scopesettings.ref2 when it is in use)    
  *ptr++ = scope_refset_get(0, 2);     //v1.00z7: the normal set (scopesettings.ref3 when it is in use)       
  *ptr++ = scope_refset_get(0, 3);     //v1.00z7: the normal set (scopesettings.ref4 when it is in use)     
  *ptr++ = scope_refset_get(0, 4);     //v1.00z7: the normal set (scopesettings.ref5 when it is in use)         
  *ptr++ = scope_refset_get(0, 5);     //v1.00z7: the normal set (scopesettings.ref6 when it is in use)          
  *ptr++ = scope_refset_get(0, 6);     //v1.00z7: the normal set (scopesettings.ref7 when it is in use)         
  *ptr++ = scope_refset_get(0, 7);     //v1.00z7: the normal set (scopesettings.ref8 when it is in use)          
  *ptr++ = scopesettings.ref_on_startup;
  
  *ptr++ = onoffRTC;
  *ptr++ = USB_CH340;
  *ptr++ = dev_mode;
  *ptr++ = tag_in_BMP;
    
  *ptr++ = mathmode;
  //refmode
  
  *ptr++ = channelA;
  *ptr++ = channelB;

  //v1.00z4: roll record length, Start in last view and the view now active (fixed places, see variables.h)
  settingsworkbuffer[OTHER_ROLLMEMORY_OFFSET]    = scopesettings.rollmemory;
  settingsworkbuffer[OTHER_STARTLASTVIEW_OFFSET] = scopesettings.startlastview;
  settingsworkbuffer[OTHER_LASTVIEW_OFFSET]      = bode_is_active() ? LAST_VIEW_BODE : spectrum_is_active() ? LAST_VIEW_SPECTRUM : LAST_VIEW_SCOPE;

#if 0     //v1.01d0: the decoder settings are in sector 711 (scope_dec_settings_save); 114..119 and 232..254 written as 0 below
  //v1.01a2: I2C decoder on / off
  //settingsworkbuffer[OTHER_I2C_OFFSET] = scope_i2c_enabled;
  //v1.01a3: and its settings
  settingsworkbuffer[OTHER_I2C_OFFSET]     = scope_i2c_settings_word();
  settingsworkbuffer[OTHER_I2C_SDA_OFFSET] = (uint16)scope_i2c_thr_mv[0];
  settingsworkbuffer[OTHER_I2C_SCL_OFFSET] = (uint16)scope_i2c_thr_mv[1];
  //v1.01b1: UART / SPI (the baud index stored + 1, so 0 of older settings gives the default)
  settingsworkbuffer[OTHER_DEC_OFFSET]      = scope_dec_settings_word();
  settingsworkbuffer[OTHER_DEC_BAUD_OFFSET] = scope_dec_baud_index() + 1;
  settingsworkbuffer[OTHER_DEC_START_OFFSET] = scope_dec_start_word();     //v1.01b2
  scope_i2c_chip_name_save(&settingsworkbuffer[DEC_CHIPNAME_OFFSET]);     //v1.01b4
  settingsworkbuffer[DEC_TRIG_OFFSET] = scope_dec_trig_word();             //v1.01b8
  scope_xc_names_save(&settingsworkbuffer[DEC_XCNAME_OFFSET]);             //v1.01c2

  //v1.01c3: the I2C chip by its SHORT name in 4 words, the 9 words after it free (0), the decoder flags
#if 0     //v1.01c8: 236..242 hold the CAN settings now, only 243..244 free
  for(index = 0; index < DEC_FREE_WORDS; index++)
    settingsworkbuffer[DEC_FREE_OFFSET + index] = 0;
#endif
  for(index = 0; index < DEC_FREE2_WORDS; index++)
    settingsworkbuffer[DEC_FREE2_OFFSET + index] = 0;

  //v1.01c8: the CAN decoder: the chosen file, the settings, the trigger ID
  scope_can_name_save(&settingsworkbuffer[DEC_CANNAME_OFFSET]);
  settingsworkbuffer[DEC_CAN_OFFSET]         = scope_can_settings_word();
  settingsworkbuffer[DEC_CANTRIG_OFFSET]     = scope_can_trig_word(0);
  settingsworkbuffer[DEC_CANTRIG_OFFSET + 1] = scope_can_trig_word(1);
  settingsworkbuffer[DEC_EXT_OFFSET]         = scope_dec_ext_word();     //v1.01c9: CAN FD data rate, DMX Inv

  settingsworkbuffer[DEC_FLAGS_OFFSET] = scope_dec_flags_word();
#endif

  //v1.01d0: the old decoder words of this sector are free: written as 0 (114..119, 232..254)
  //for(index = OTHER_I2C_OFFSET; index <= OTHER_DEC_START_OFFSET; index++)
  //  settingsworkbuffer[index] = 0;
  //v1.01d5: word 114 holds the trace flags now, 115..119 still free (0)
  for(index = OTHER_I2C_OFFSET + 1; index <= OTHER_DEC_START_OFFSET; index++)
    settingsworkbuffer[index] = 0;

  settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] = scopesettings.autosinx_off ? TRACEFLAG_AUTO_NO_SINX : 0;
  settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] |= trig_inv_screen ? TRACEFLAG_TRIG_INV_SCREEN : 0;     //v1.01h9
  settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] |= trig_keep_volts ? TRACEFLAG_TRIG_KEEP_VOLTS : 0;     //v1.01i1
  settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] |= save_ask_name ? TRACEFLAG_SAVE_ASK_NAME : 0;       //v1.01i1
  settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] |= ref_show_name ? TRACEFLAG_REF_SHOW_NAME : 0;       //v1.01i1
  settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] |= hmove_bar_only ? 0 : TRACEFLAG_HMOVE_DRAG;         //v1.01i5: inverted bit

  //v1.01f2: the DC offsets kept during AC coupling (mV at the input) with their valid bits
  settingsworkbuffer[DC_SAVED_CH1_OFFSET]   = (uint16)scope_dc_saved_mv[0];
  settingsworkbuffer[DC_SAVED_CH2_OFFSET]   = (uint16)scope_dc_saved_mv[1];
  settingsworkbuffer[DC_SAVED_VALID_OFFSET] = DC_SAVED_MAGIC | (scope_dc_saved_ok[0] ? 1 : 0) | (scope_dc_saved_ok[1] ? 2 : 0);

  //v1.01k1: USB photo format
  settingsworkbuffer[USB_PHOTO_OFFSET] = USB_PHOTO_MAGIC | ((usb_photo_format <= 2) ? usb_photo_format : 0);

  for(index = DEC_CHIPNAME_OFFSET; index < (DEC_XCNAME_OFFSET + 8); index++)
    settingsworkbuffer[index] = 0;

  //v1.01f6: start flags (word 244, after the clearing above)
  settingsworkbuffer[OTHER_STARTFLAGS_OFFSET] = scopesettings.startpic_off ? STARTFLAG_NO_PICTURE : 0;

  //v1.01f9: generator source (words 245..252, after the clearing above): external profile file name and channel
  gen_settings_save(&settingsworkbuffer[GEN_SETTINGS_OFFSET]);

  //v1.00z7: on states of the roll REF set (bit 0 REF1 .. bit 7 REF8)
  {
    uint32 r, m = 0;

    for(r = 0; r < 8; r++)
      if(scope_refset_get(1, r))
        m |= 1 << r;

    settingsworkbuffer[OTHER_REFROLL_OFFSET] = m;
  }
  

  
//================================================================
  //Point to the cursor settings                    7
  ptr = &settingsworkbuffer[CURSOR_SETTING_OFFSET];
  
  //Save the time cursor settings
  *ptr++ = scopesettings.timecursorsenable;
  *ptr++ = scopesettings.timecursor1position;
  *ptr++ = scopesettings.timecursor2position;

  //Save the volt cursor settings
  *ptr++ = scopesettings.voltcursorsenable;
  *ptr++ = scopesettings.voltcursor1position;
  *ptr++ = scopesettings.voltcursor2position;
  //Save cursor settings
  *ptr++ = scopesettings.lockcursors;   //lock move cursors
  //v1.00s4: transparent measurements (8th of the 16 cursor setting words, free before)
  *ptr++ = scopesettings.transparentmeasures;
  //v1.00v3: CSV export switches (9th word)
  *ptr++ = scopesettings.csvexport;
  //v1.00w5: trace width (10th word), v1.00w6: persistence (11th word)
  *ptr++ = scopesettings.thicktrace;
  *ptr++ = scopesettings.persistence;
  //v1.00x9: trigger position Min / Max and trigger hysteresis (12th..14th word)
  *ptr++ = scopesettings.trigposmin;
  *ptr++ = scopesettings.trigposmax;
  *ptr++ = scopesettings.trighyst;
  //v1.00y6: Bode start hint off, tap V/div off (15th and 16th word; 0 = on, as older settings read)
  *ptr++ = scopesettings.bodehint_off;
  *ptr++ = scopesettings.tapvdiv_off;

//================================================================
  //Point to the first measurement enable setting   28
  ptr = &settingsworkbuffer[MEASUREMENT_SETTING_OFFSET];
  
  //Save the measurements source states
  *ptr++ = scopesettings.source1_measures;
  *ptr++ = scopesettings.source2_measures;
  
  //Save the measurements enable states
  *ptr++ = scopesettings.hide_values_CH1;
  *ptr++ = scopesettings.hide_values_CH2;

  for(channel=0;channel<2;channel++)
  {
    //12 measurements per channel
    for(index=0;index<12;index++)
    {
      //Copy the current measurement state and point to the next one
      *ptr++ = scopesettings.measuresstate[channel][index];
    }
  }
  
//================================================================
  //Point to the calibration settings               12
  ptr = &settingsworkbuffer[CALIBRATION_SETTING_OFFSET];

  //Copy the working set values to the saved values
  for(index=0;index<6;index++,ptr++)
    {
    //Copy the data for both channels
    ptr[0] = scopesettings.channel1.dc_calibration_offset[index];
    ptr[6] = scopesettings.channel2.dc_calibration_offset[index];
    }
  
//================================================================
  //Point to the calibration settings               4
  ptr = &settingsworkbuffer[CALIBRATION_SETTING_OFFSET_C];
  
  //Save the ADC compensation values
  *ptr++ = scopesettings.channel1.adc1compensation;
  *ptr++ = scopesettings.channel1.adc2compensation;
  *ptr++ = scopesettings.channel2.adc1compensation;
  *ptr++ = scopesettings.channel2.adc2compensation;
  
//================================================================
  //Point to the FPGA settings               12 opravit
  ptr = &settingsworkbuffer[FPGA_SETTING_OFFSET];
  
  *ptr++ = fpgasettings.gen_enable;
  *ptr++ = fpgasettings.gen_wave_select;   
  *ptr++ = fpgasettings.gen_freq >> 16;       //int32 !!!
  *ptr++ = fpgasettings.gen_freq & 0xFFFF;    //int32 !!!
  *ptr++ = fpgasettings.gen_duty;   
  *ptr++ = fpgasettings.gen_ampl;         
  *ptr++ = fpgasettings.gen_offset;      
  *ptr++ = fpgasettings.gen_phase;         
  
  *ptr++ = fpgasettings.totalsamples;
  *ptr++ = fpgasettings.settriggerpoint;
  *ptr++ = fpgasettings.en_holdoff_trigger;
  //*ptr++ = fpgasettings.value_holdoff_trigger;
  //v1.00x5: the old word keeps the value in ms (rounded), the exact value in 5 ns clocks in the next two words (free)
  *ptr++ = (uint16)((fpgasettings.holdoff_ticks / 200000) > 0xFFFF ? 0xFFFF : (fpgasettings.holdoff_ticks / 200000));
  *ptr++ = (uint16)(fpgasettings.holdoff_ticks >> 16);
  *ptr++ = (uint16)(fpgasettings.holdoff_ticks & 0xFFFF);
  //v1.00y1: ADC capture stages of FPGA 0x2050 (0x63), 0 = not calibrated (15th word of the 16)
  *ptr++ = fpgasettings.adc_capsel;
  //v1.01m0: word 207 (the 16th): FPGA bus CLK, 0xB500 | level (0 Fast .. 3 Slowest); older settings: no 0xB5 = Fast
  *ptr++ = (uint16)(FPGA_BUS_CLK_MAGIC | (fpga_bus_clk & 3));
  
  //v1.00v2: the frequency response settings (Start, Stop, Points, Settle, CH range, Display)
  bode_settings_save(&settingsworkbuffer[BODE_SETTING_OFFSET]);

  //v1.00v4: the spectrum analyser settings
  spectrum_settings_save(&settingsworkbuffer[SPECTRUM_SETTING_OFFSET]);
  
//-----------------------------------------------------------------
  
  //Calculate a checksum over the settings data
  for(index=2;index<256;index++)//256
  {
    checksum += settingsworkbuffer[index];
  }
  
  //Save the checksum
  settingsworkbuffer[0] = checksum >> 16;
  settingsworkbuffer[1] = checksum;
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_restore_config_data(void)
{
  uint32  channel;
  uint32  index;
  uint32  checksum = 0;
  uint32  tmp = 0;
  uint16 *ptr;

  //Calculate a checksum over the loaded data
  for(index=2;index<256;index++)
  {
    checksum += settingsworkbuffer[index];
  }
  
  //Check if the checksum is a match as well as the version number
  if((settingsworkbuffer[0] == (checksum >> 16)) && (settingsworkbuffer[1] == (checksum & 0xFFFF)) && (settingsworkbuffer[2] == SETTING_SECTOR_VERSION_HIGH) && (settingsworkbuffer[3] == SETTING_SECTOR_VERSION_LOW))
  {
    //Point to the channel 1 settings
    ptr = &settingsworkbuffer[CHANNEL1_SETTING_OFFSET];

    //Restore the channel 1 settings
    scopesettings.channel1.enable            = *ptr++;
    scopesettings.channel1.coupling          = *ptr++;
    scopesettings.channel1.magnification     = *ptr++;
    scopesettings.channel1.V_A               = *ptr++;
    scopesettings.channel1.displayvoltperdiv = *ptr++;
    scopesettings.channel1.samplevoltperdiv  = *ptr++;
    scopesettings.channel1.fftenable         = *ptr++;
  scopesettings.channel1.fftenable = 0;     //v1.00z3: no FFT in the channel menu any more, never on
    scopesettings.channel1.traceposition     = *ptr++;
    scopesettings.channel1.triggerverticalposition= *ptr++;
    scopesettings.channel1.dcoffset          = *ptr++;
    scopesettings.channel1.invert            = *ptr++;

    //Point to the channel 2 settings
    ptr = &settingsworkbuffer[CHANNEL2_SETTING_OFFSET];

    //Restore the channel 2 settings
    scopesettings.channel2.enable            = *ptr++;
    scopesettings.channel2.coupling          = *ptr++;
    scopesettings.channel2.magnification     = *ptr++;
    scopesettings.channel2.V_A               = *ptr++;
    scopesettings.channel2.displayvoltperdiv = *ptr++;
    scopesettings.channel2.samplevoltperdiv  = *ptr++;
    scopesettings.channel2.fftenable         = *ptr++;
  scopesettings.channel2.fftenable = 0;     //v1.00z3: no FFT in the channel menu any more, never on
    scopesettings.channel2.traceposition     = *ptr++;
    scopesettings.channel2.triggerverticalposition= *ptr++; 
    scopesettings.channel2.dcoffset          = *ptr++;
    scopesettings.channel2.invert            = *ptr++;

    //Point to the trigger settings
    ptr = &settingsworkbuffer[TRIGGER_SETTING_OFFSET];

    //Restore trigger settings
    scopesettings.timeperdiv                 = *ptr++;
    scopesettings.samplerate                 = *ptr++;
    scopesettings.triggermode                = *ptr++;
    scopesettings.triggeredge                = *ptr++;
    scopesettings.triggerchannel             = *ptr++;
    scopesettings.triggerlevel               = *ptr++;
    tmp                                      = *ptr++; 
    scopesettings.triggerhorizontalposition  =tmp<<16;
    scopesettings.triggerhorizontalposition += *ptr++; //int32 !!!
    //scopesettings.triggerhorizontalposition = 357;
    scopesettings.triggerverticalposition    = *ptr++;
    scopesettings.trigger_position_mem       = *ptr++;
    
    //Point to the other settings
    ptr = &settingsworkbuffer[OTHER_SETTING_OFFSET];

    //Restore the other settings
    scopesettings.movespeed        = *ptr++;
    scopesettings.rightmenustate   = *ptr++;
    if(scopesettings.rightmenustate > 1) scopesettings.rightmenustate = 0;     //v1.01f3: the DC shift cal pages 2..4 are gone
    scopesettings.confirmationmode = *ptr++;
    scopesettings.screenbrightness = *ptr++;
    scopesettings.gridbrightness   = *ptr++;
    scopesettings.gridenable       = 1; 
    scopesettings.alwaystrigger50  = *ptr++;
    scopesettings.xymodedisplay    = *ptr++;
    scopesettings.long_mode        = *ptr++;
    scopesettings.average_mode     = *ptr++;
    if(scopesettings.average_mode >= AVERAGE_MODES) scopesettings.average_mode = 0;   //v1.00w2
    scopesettings.ACQ_trace        = *ptr++;
    if(scopesettings.ACQ_trace >= TRACE_MODES) scopesettings.ACQ_trace = 0;   //v1.00v8
    //scopesettings.long_memory      = 0;           //docasne zrusene, aj v file setup zrusene
    scopesettings.new_autosetup    = *ptr++;
    scopesettings.maxlight         = *ptr++;
    scopesettings.ref1             = *ptr++;     
    scopesettings.ref2             = *ptr++;     
    scopesettings.ref3             = *ptr++;     
    scopesettings.ref4             = *ptr++;     
    scopesettings.ref5             = *ptr++;         
    scopesettings.ref6             = *ptr++;          
    scopesettings.ref7             = *ptr++;         
    scopesettings.ref8             = *ptr++;
    scopesettings.ref_on_startup   = *ptr++;
    
    onoffRTC    = *ptr++;
    USB_CH340   = *ptr++;   //0-USB like MAss storage, 1-serial port
    //USB_CH340   = 0;        //0-USB like MAss storage, 1-serial port
    dev_mode    = *ptr++; 
    tag_in_BMP  = *ptr++; 
    
    mathmode = *ptr++; 
    channelA = *ptr++; 
    channelB = *ptr++; //19

    //v1.00z4: roll record length (3000, 6000, 9000, 12000 or 16000; 0 in older settings), Start in last view
    scopesettings.rollmemory    = scope_roll_memory_valid(settingsworkbuffer[OTHER_ROLLMEMORY_OFFSET]);
    scopesettings.startlastview = settingsworkbuffer[OTHER_STARTLASTVIEW_OFFSET] ? 1 : 0;
    scopesettings.lastview      = settingsworkbuffer[OTHER_LASTVIEW_OFFSET];
    if(scopesettings.lastview > LAST_VIEW_BODE) scopesettings.lastview = LAST_VIEW_SCOPE;

#if 0     //v1.01d0: the decoder settings come from sector 711 (scope_dec_settings_load), not from here
    //v1.01a2: I2C decoder on / off (0 in older settings)
    //scope_i2c_enabled = settingsworkbuffer[OTHER_I2C_OFFSET] ? 1 : 0;
    //v1.01a3: and its settings (older settings: 0 = off, automatic threshold, 7 bit, hex, 1.65 V)
    scope_i2c_settings_set(settingsworkbuffer[OTHER_I2C_OFFSET], settingsworkbuffer[OTHER_I2C_SDA_OFFSET], settingsworkbuffer[OTHER_I2C_SCL_OFFSET]);
    scope_i2c_chip_name_load(&settingsworkbuffer[DEC_CHIPNAME_OFFSET]);     //v1.01b4
    scope_dec_trig_set(settingsworkbuffer[DEC_TRIG_OFFSET]);                 //v1.01b8
    scope_xc_names_load(&settingsworkbuffer[DEC_XCNAME_OFFSET]);             //v1.01c2
    scope_dec_flags_set(settingsworkbuffer[DEC_FLAGS_OFFSET]);               //v1.01c3

    //v1.01c6: one time: settings saved before the clean marker may hold the rest of the old I2C chip NAME in 236..244;
    //they are zeroed here (in RAM) and the next save writes them as 0 with the marker (scope_dec_flags_word). The
    //checksum stays right because it is made new at every save.
    if(!(settingsworkbuffer[DEC_FLAGS_OFFSET] & DEC_FLAGS_CLEAN))
    {
      for(index = 0; index < DEC_FREE_WORDS; index++)
        settingsworkbuffer[DEC_FREE_OFFSET + index] = 0;

      settingsworkbuffer[DEC_FLAGS_OFFSET] |= DEC_FLAGS_CLEAN;
    }

    //v1.01c8: the CAN decoder (after the clean-up above: older settings give the defaults, 500 k, RX/TX, trigger off)
    scope_can_name_load(&settingsworkbuffer[DEC_CANNAME_OFFSET]);
    scope_can_settings_set(settingsworkbuffer[DEC_CAN_OFFSET], settingsworkbuffer[DEC_CANTRIG_OFFSET], settingsworkbuffer[DEC_CANTRIG_OFFSET + 1]);
    scope_dec_ext_set(settingsworkbuffer[DEC_EXT_OFFSET]);     //v1.01c9
    //v1.01b1: UART / SPI
    scope_dec_settings_set(settingsworkbuffer[OTHER_DEC_OFFSET], settingsworkbuffer[OTHER_DEC_BAUD_OFFSET] ? (settingsworkbuffer[OTHER_DEC_BAUD_OFFSET] - 1) : 5);
    //v1.01b2: the start settings (on / off, protocol, Auto threshold) applied, LIN baud rate
    scope_dec_start_set(settingsworkbuffer[OTHER_DEC_START_OFFSET]);
#endif

    //v1.00z7: the roll REF set's on states (0 in older settings)
    scope_refset_loaded(settingsworkbuffer[OTHER_REFROLL_OFFSET] & 0xFF);

    //v1.01d5: trace flags (0 in older settings: Auto with Sin x)
    scopesettings.autosinx_off = (settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] & TRACEFLAG_AUTO_NO_SINX) ? 1 : 0;

    //v1.01h9: the edge of an inverted trigger channel (0 in older settings: of the input)
    trig_inv_screen = (settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] & TRACEFLAG_TRIG_INV_SCREEN) ? 1 : 0;
    trig_keep_volts = (settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] & TRACEFLAG_TRIG_KEEP_VOLTS) ? 1 : 0;     //v1.01i1
    save_ask_name   = (settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] & TRACEFLAG_SAVE_ASK_NAME) ? 1 : 0;
    ref_show_name   = (settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] & TRACEFLAG_REF_SHOW_NAME) ? 1 : 0;
    hmove_bar_only  = (settingsworkbuffer[OTHER_TRACEFLAGS_OFFSET] & TRACEFLAG_HMOVE_DRAG) ? 0 : 1;     //v1.01i5: 0 in older settings = on

    //v1.01f6: start flags (0 in older settings: the startup picture shown)
    scopesettings.startpic_off = (settingsworkbuffer[OTHER_STARTFLAGS_OFFSET] & STARTFLAG_NO_PICTURE) ? 1 : 0;

    //v1.01f9: generator source (no magic in older settings: internal); the profile is read from the card when needed
    gen_settings_load(&settingsworkbuffer[GEN_SETTINGS_OFFSET]);

    //v1.01f2: the DC offsets kept during AC coupling (older settings: no magic, nothing kept)
    if((settingsworkbuffer[DC_SAVED_VALID_OFFSET] & 0xFFFC) == DC_SAVED_MAGIC)
    {
      scope_dc_saved_mv[0] = (int16)settingsworkbuffer[DC_SAVED_CH1_OFFSET];
      scope_dc_saved_mv[1] = (int16)settingsworkbuffer[DC_SAVED_CH2_OFFSET];
      scope_dc_saved_ok[0] = (settingsworkbuffer[DC_SAVED_VALID_OFFSET] & 1) ? 1 : 0;
      scope_dc_saved_ok[1] = (settingsworkbuffer[DC_SAVED_VALID_OFFSET] & 2) ? 1 : 0;
    }
    else
    {
      scope_dc_saved_ok[0] = 0;
      scope_dc_saved_ok[1] = 0;
    }

    //v1.01k1: USB photo format (older settings: no magic, BMP)
    if((settingsworkbuffer[USB_PHOTO_OFFSET] & 0xFFF0) == USB_PHOTO_MAGIC)
      usb_photo_format = settingsworkbuffer[USB_PHOTO_OFFSET] & 0x03;
    else
      usb_photo_format = 0;

    if(usb_photo_format > 2)
      usb_photo_format = 0;

    //scopesettings.channel1.invert = 0; //signal inverted
    
    //Point to the cursor settings
    ptr = &settingsworkbuffer[CURSOR_SETTING_OFFSET];

    //Restore the time cursor settings
    scopesettings.timecursorsenable   = *ptr++;
    scopesettings.timecursor1position = *ptr++;
    scopesettings.timecursor2position = *ptr++;

    //Restore the volt cursor settings
    scopesettings.voltcursorsenable   = *ptr++;
    scopesettings.voltcursor1position = *ptr++;
    scopesettings.voltcursor2position = *ptr++;
    //Restore cursor settings
    scopesettings.lockcursors         = *ptr++;
    //v1.00s4: transparent measurements
    scopesettings.transparentmeasures = (*ptr++) ? 1 : 0;
    //v1.00v3: CSV export switches
    //scopesettings.csvexport = (*ptr++) & (CSV_EXPORT_SCOPE | CSV_EXPORT_BODE | CSV_EXPORT_SPECTRUM);
    scopesettings.csvexport = (*ptr++) & (CSV_EXPORT_SCOPE | CSV_EXPORT_BODE | CSV_EXPORT_SPECTRUM | CSV_EXPORT_DECODER);     //v1.01c4
    //v1.00w5: trace width, v1.00w6: persistence (0 in older settings)
    scopesettings.thicktrace  = (*ptr++) ? 1 : 0;
    scopesettings.persistence = *ptr++;
    if(scopesettings.persistence >= PERSIST_MODES) scopesettings.persistence = 0;
    //v1.00x9: trigger position Min / Max, hysteresis (older settings: 0 there, then the defaults)
    scopesettings.trigposmin = *ptr++;
    scopesettings.trigposmax = *ptr++;
    scopesettings.trighyst   = *ptr++;
    if((scopesettings.trigposmin < 1)  || (scopesettings.trigposmin > 45))  scopesettings.trigposmin = TRIG_POS_MIN_DEFAULT;
    if((scopesettings.trigposmax < 55) || (scopesettings.trigposmax > 100)) scopesettings.trigposmax = TRIG_POS_MAX_DEFAULT;

    if(scopesettings.trighyst > TRIG_HYST_MAX) scopesettings.trighyst = 0;
    //v1.00y6
    scopesettings.bodehint_off = (*ptr++) ? 1 : 0;
    scopesettings.tapvdiv_off  = (*ptr++) ? 1 : 0;

    //Point to the first measurement enable setting
    ptr = &settingsworkbuffer[MEASUREMENT_SETTING_OFFSET];

    //Restore the measurements source states
    scopesettings.source1_measures = *ptr++;
    scopesettings.source2_measures = *ptr++;
  
    //Restore the measurements enable states
    scopesettings.hide_values_CH1 = *ptr++;
    scopesettings.hide_values_CH2 = *ptr++;
    
    for(channel=0;channel<2;channel++)
    {
      //12 measurements per channel
      for(index=0;index<12;index++)
      {
        //Copy the current measurement state and point to the next one
        scopesettings.measuresstate[channel][index] = *ptr++;
      }
    }
    //Load reference waveforms
    scope_load_ALLREF_file();
    //--------------------------------------------------------------------------
    //Load input calibration value 
    scope_load_input_calibration_data();
    
  //================================================================
  //Point to the FPGA settings               12 
  ptr = &settingsworkbuffer[FPGA_SETTING_OFFSET];
    
  fpgasettings.gen_enable       = *ptr++;  
  fpgasettings.gen_wave_select  = *ptr++;   
  tmp                           = *ptr++; 
  fpgasettings.gen_freq         = tmp << 16;
  fpgasettings.gen_freq         += *ptr++;    //int32 !!!
  fpgasettings.gen_duty         = *ptr++;
  fpgasettings.gen_ampl         = *ptr++;         
  fpgasettings.gen_offset       = *ptr++;      
  fpgasettings.gen_phase        = *ptr++; 

  fpgasettings.totalsamples           = *ptr++;
  fpgasettings.settriggerpoint        = *ptr++;
  fpgasettings.en_holdoff_trigger     = *ptr++;
  fpgasettings.value_holdoff_trigger  = *ptr++;
  //v1.00x5: exact value in 5 ns clocks; settings of older versions have 0 there: from the ms value
  tmp                                 = *ptr++;
  fpgasettings.holdoff_ticks          = (tmp << 16) | *ptr++;
  fpgasettings.adc_capsel             = *ptr++;     //v1.00y1 (0 in older settings: not calibrated)
  tmp                                 = *ptr++;     //v1.01m0: word 207, FPGA bus CLK
  fpga_bus_clk_set(((tmp & 0xFF00) == FPGA_BUS_CLK_MAGIC) ? (tmp & 3) : 0);

  if((fpgasettings.holdoff_ticks == 0) && fpgasettings.value_holdoff_trigger)
    fpgasettings.holdoff_ticks = (uint32)((fpgasettings.value_holdoff_trigger > 21000) ? 21000 : fpgasettings.value_holdoff_trigger) * 200000;

  //v1.00x8: at most 21 s
  if(fpgasettings.holdoff_ticks > 4200000000u)
    fpgasettings.holdoff_ticks = 4200000000u;

  //v1.00v2: the frequency response settings (kept as they are when the words were never written)
  bode_settings_load(&settingsworkbuffer[BODE_SETTING_OFFSET]);

  //v1.00v4: the spectrum analyser settings
  spectrum_settings_load(&settingsworkbuffer[SPECTRUM_SETTING_OFFSET]);
  
  //---------------------------------------------------------------------------- 
  }
  else
  {
    //Load a default set on failure
    scope_reset_config_data();
    
#if DEV_KEEP_FOREIGN_SETTINGS
    //Development build: the settings on the card are left alone (see variables.h)
#else
    //Save it to the SD card
    scope_save_configuration_data();
#endif
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

#ifndef USE_TP_CONFIG
#ifdef SAVE_TP_CONFIG
void save_tp_config(void)
{
  //Create a file for the touch panel configuration. Fails if it already exists
  if(f_open(&viewfp, "FNIRSI_1013D_tp_config.bin", FA_CREATE_NEW | FA_WRITE | FA_READ) == FR_OK)
  {
    //Write the touch panel configuration to the sd card
    f_write(&viewfp, tp_config_data, sizeof(tp_config_data), 0);

    //Close the file to finish the write
    f_close(&viewfp);
  }
}
#endif
#endif

//----------------------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00v3: CSV export. The CSV gets the name of the file just saved (viewfilename) with the extension .csv. The text is
//put together in a buffer and written in blocks.

#if 0 //v1.01k3: 32 KB buffer (whole sector aligned writes), the counter in a register, numbers without 64 bit divisions
static char csv_buf[4096];

static void csv_flush(void)
{
  if(csv_len && (csv_result == FR_OK))
    csv_result = f_write(&csv_fp, csv_buf, csv_len, 0);

  csv_len = 0;
}

void csv_puts(const char *t)
{
  while(*t)
  {
    if(csv_len >= sizeof(csv_buf))
      csv_flush();

    csv_buf[csv_len++] = *t++;
  }
}

//Signed value with 'decimals' decimals of a value scaled by 10^decimals
void csv_putfixed(int64 v, int decimals)
{
  char   t[24];
  int    i = 23, d;
  uint64 u;

  t[i--] = 0;

  if(v < 0)
    u = -v;
  else
    u = v;

  for(d = 0; d < decimals; d++)
  {
    t[i--] = '0' + (u % 10);
    u /= 10;
  }

  if(decimals)
    t[i--] = '.';

  do
  {
    t[i--] = '0' + (u % 10);
    u /= 10;
  } while(u);

  if(v < 0)
    t[i--] = '-';

  csv_puts(&t[i + 1]);
}

#endif
static uint32 csv_len;
static FIL csv_fp;
static uint32 csv_result;

//v1.01k3: the CSV text buffer, written in whole 32 KB blocks (file offsets on sector boundaries)
#define CSV_BUF_SIZE     32768
static uint32 csv_buf32[CSV_BUF_SIZE / 4];
#define csv_buf          ((char *)csv_buf32)

static void csv_flush(void)
{
  if(csv_len && (csv_result == FR_OK))
    csv_result = f_write(&csv_fp, csv_buf, csv_len, 0);

  csv_len = 0;
}

void csv_puts(const char *t)
{
  uint32 n = csv_len;
  char  *b = csv_buf;

  while(*t)
  {
    if(n >= CSV_BUF_SIZE)
    {
      csv_len = n;
      csv_flush();
      n = 0;
    }

    b[n++] = *t++;
  }

  csv_len = n;
}

//Signed value with 'decimals' decimals of a value scaled by 10^decimals (the same text as before). The digits come
//from 32 bit numbers (the compiler divides those by 10 with a multiplication); a value above 32 bits is split in parts
//of 9 digits with one 64 bit division each
void csv_putfixed(int64 v, int decimals)
{
  char   dg[24], t[28];
  int    nd = 0, k;
  uint64 u = (v < 0) ? (uint64)(-v) : (uint64)v;
  uint32 x;
  char  *b;

  while(u >> 32)
  {
    uint64 q = u / 1000000000ULL;

    x = (uint32)(u - (q * 1000000000ULL));

    for(k = 0; k < 9; k++)
    {
      dg[nd++] = '0' + (x % 10);
      x /= 10;
    }

    u = q;
  }

  x = (uint32)u;

  do
  {
    dg[nd++] = '0' + (x % 10);
    x /= 10;
  } while(x);

  //At least one digit before the point
  while(nd < (decimals + 1))
    dg[nd++] = '0';

  //Into t, then into the buffer (full 32 KB blocks)
  b = t;

  if(v < 0)
    *b++ = '-';

  for(k = nd - 1; k >= decimals; k--)
    *b++ = dg[k];

  if(decimals)
  {
    *b++ = '.';

    for(k = decimals - 1; k >= 0; k--)
      *b++ = dg[k];
  }

  *b = 0;
  csv_puts(t);
}

//Open the CSV for the file just saved (viewfilename). Returns FR_OK
uint32 csv_open(void)
{
  char   name[100];
  uint32 l = 0;

  //v1.01i1: a name of its own (a named file, Export)
  if(csv_name_override)
  {
    csv_len    = 0;
    csv_result = f_open(&csv_fp, csv_name_override, FA_CREATE_ALWAYS | FA_WRITE);

    return(csv_result);
  }

  //Length of the name (strlen is not linked in this firmware)
  while(viewfilename[l] && (l < sizeof(name)))
    l++;

  if((l < 4) || (l >= (sizeof(name) - 1)))
    return(FR_INVALID_NAME);

  strcpy(name, viewfilename);
  strcpy(&name[l - 4], ".csv");

  csv_len    = 0;
  csv_result = f_open(&csv_fp, name, FA_CREATE_ALWAYS | FA_WRITE);

  return(csv_result);
}

uint32 csv_close(void)
{
  csv_flush();
  f_close(&csv_fp);

  return(csv_result);
}

#if 0     //v1.01d6: with the DC offset below
//Microvolts of an ADC code of a channel (code 128 is 0 V, as the voltage measurements use it)
static int64 csv_code_uv(PCHANNELSETTINGS s, int32 code)
{
  uint32 r = (s->samplevoltperdiv < 7) ? s->samplevoltperdiv : 6;
  uint32 m = (s->magnification < 7) ? s->magnification : 1;
  const VOLTCALCDATA *v = &volt_calc_data[m][r];

  //uV per code = input_calibration * mul_factor * 10 / 2^21 (volt_scale 4 counts in units 1000x larger)
  return((((int64)(code - 128) * s->input_calibration[r] * v->mul_factor * 10 * ((v->volt_scale > 3) ? 1000 : 1))) >> 21);
}
#endif

//v1.01d6: the DC offset of a channel in 1/16 code, as the measurements add it (fpga_control.c acal_meas_begin)
static int32 csv_shift16(PCHANNELSETTINGS s)
{
#if 0     //v1.01f1: hand tuned dc_shift_value only
  return(s->dc_shift_value ? ((s->dcoffset * 1600) / s->dc_shift_value) : 0);
#endif
  return(channel_dc_shift16(s));     //v1.01f1: as the measurements (calibrated step per range when there is one)
}

//Microvolts (microamperes with V_A) of an ADC code of a channel (code 128 is 0 V, as the voltage measurements use it);
//v1.01d6: with the channel's DC offset (shift16, 1/16 code) as the measurements count it
static int64 csv_code_uv(PCHANNELSETTINGS s, int32 code, int32 shift16)
{
  uint32 r = (s->samplevoltperdiv < 7) ? s->samplevoltperdiv : 6;
  uint32 m = (s->magnification < 7) ? s->magnification : 1;
  const VOLTCALCDATA *v = &volt_calc_data[m][r];

  //uV per code = input_calibration * mul_factor * 10 / 2^21 (volt_scale 4 counts in units 1000x larger); in 1/16 code
  //2^25
  return((((int64)((code - 128) * 16 + shift16) * s->input_calibration[r] * v->mul_factor * 10 * ((v->volt_scale > 3) ? 1000 : 1))) >> 25);
}

//The scope record: sample number, time from the trigger point in seconds, CH1 and CH2 in volts
uint32 scope_csv_write_waveform(void)
{
  uint8  *b1 = (uint8 *)channel1tracebuffer;
  uint8  *b2 = (uint8 *)channel2tracebuffer;
  uint32  n = fpgasettings.totalsamples, i;
  uint64  fs = sample_rate[scopesettings.samplerate];
  int64   t_ns;
  int32   sh1 = csv_shift16(&scopesettings.channel1), sh2 = csv_shift16(&scopesettings.channel2);     //v1.01d6

  if(csv_open() != FR_OK)
    return(csv_result);

  if(fs == 0)
    fs = 1;

  //csv_puts("Sample,Time_s,CH1_V,CH2_V\r\n");
  //v1.01d6: _A for a channel in amperes
  csv_puts(scopesettings.channel1.V_A ? "Sample,Time_s,CH1_A," : "Sample,Time_s,CH1_V,");
  csv_puts(scopesettings.channel2.V_A ? "CH2_A\r\n" : "CH2_V\r\n");

  //v1.00z1: a logger roll record: its columns (oldest first), one every time/div / 50, the time from the oldest column
  //(time/div of the roll time bases 0 .. 8: 50 s .. 100 ms)
  if(roll_file_count)
    n = roll_file_count;

  for(i = 0; i < n; i++)
  {
    if(roll_file_count && (scopesettings.timeperdiv < 9))
    {
      static const uint32 roll_tdiv_ms[9] = { 50000, 20000, 10000, 5000, 2000, 1000, 500, 200, 100 };

      t_ns = (int64)i * ((int64)roll_tdiv_ms[scopesettings.timeperdiv] * 20000LL);     //ms * 1e6 / 50
    }
    else
    t_ns = (((int64)i - (int64)disp_trigger_index) * 1000000000LL) / (int64)fs;

    csv_putfixed(i, 0);
    csv_puts(",");
    csv_putfixed(t_ns, 9);
    csv_puts(",");

    if(scopesettings.channel1.enable)
      csv_putfixed(csv_code_uv(&scopesettings.channel1, b1[i], sh1), 6);

    csv_puts(",");

    if(scopesettings.channel2.enable)
      csv_putfixed(csv_code_uv(&scopesettings.channel2, b2[i], sh2), 6);

    csv_puts("\r\n");
  }

  return(csv_close());
}

//==================================================================================================================================
//v1.01i1: file names (descriptions) of the saved files.
//The files keep their numbers (\waveforms\17.wav ...): every place builds a file name from its number
//(scope_print_file_name) and the start sync removes list entries whose file is missing, so a real rename would break
//them. A name is a description kept in names.txt in the folder of the type (lines "17;Power supply ripple", readable and
//editable on a PC), shown in the lists and viewers instead of the number (the time stamp stays). It is written into the
//file too, so it goes with a copy: .wav and .ref in the free setup words 226..239 (226 the magic, the wave checksum in
//word 0 corrected), .spc and .bod as a 32 byte block after the data (their loaders read fixed sizes, older firmware
//ignores the block). Pictures: in the BMP tag only (written when the picture is saved).

#define FNAME_MAGIC        0x454D414Eu     //"NAME" (little endian)
#define FNAME_WORD         226             //setup word of the magic, the text in the 13 words after it
#define FNAME_TRAILER      32              //the block after .spc / .bod data: magic + 28 bytes text

//The REF setup has the channel settings from word 8: they must end before the name words
typedef char fname_ref_fits[((8 * 4) + sizeof(CHANNELSETTINGS) <= (FNAME_WORD * 4)) ? 1 : -1];

static char   fname_cache[VIEW_MAX_ITEMS][FILE_NAME_MAX + 1];     //index = file number (1 .. 999)
static int32  fname_type  = -1;                                   //the type the cache belongs to
static uint8  fname_dirty = 0;
static FIL    fname_fp;
static char   fname_buf[(VIEW_MAX_ITEMS * (FILE_NAME_MAX + 6)) + 128];
static uint32 fname_hdr[VIEW_NUMBER_OF_SETTINGS];

static uint8 fname_ref_valid;     //(the REF names list, below)
char  save_pending_label[FILE_NAME_MAX + 1];     //the name given in the Ask for a name on SAVE window
const char *csv_name_override = 0;               //csv_open: this name instead of the one of viewfilename

static uint32 fname_len(const char *s)
{
  uint32 n = 0;

  while(s[n])
    n++;

  return(n);
}

//"\waveforms\names.txt"
static void fname_list_path(char *p, uint32 type)
{
  memcpy(p, view_file_path[type].name, view_file_path[type].length);
  strcpy(&p[view_file_path[type].length], "names.txt");
}

//"\waveforms\17.wav"
void scope_file_path(char *p, uint32 type, uint32 number)
{
  char   b[8];
  uint32 i = 8, l = view_file_path[type].length;

  do
  {
    b[--i] = '0' + (number % 10);
    number /= 10;
  } while(number && i);

  memcpy(p, view_file_path[type].name, l);
  memcpy(&p[l], &b[i], 8 - i);
  l += 8 - i;
  memcpy(&p[l], view_file_extension[type], 5);
}

//A name as it is kept: printable ASCII without ';', no spaces at the ends, at most FILE_NAME_MAX characters
static void fname_clean(char *d, const char *s)
{
  uint32 n = 0;

  while(*s == ' ')
    s++;

  while(*s && (n < FILE_NAME_MAX))
  {
    char c = *s++;

    if((c < 0x20) || (c > 0x7E) || (c == ';'))
      c = '_';

    d[n++] = c;
  }

  while(n && (d[n - 1] == ' '))
    n--;

  d[n] = 0;
}

void scope_names_flush(void)
{
  char   path[40];
  uint32 n, l = 0, any = 0;
  char   num[8];

  if(!fname_dirty || (fname_type < 0))
    return;

  fname_dirty = 0;

  if(fname_type == VIEW_TYPE_REF)
    fname_ref_valid = 0;
  fname_list_path(path, fname_type);

  my_strcpy(fname_buf, "# FNIRSI 1013D file names: number;name (the file is <number>.<extension> in this folder)\r\n");
  l = fname_len(fname_buf);

  for(n = 1; n < VIEW_MAX_ITEMS; n++)
  {
    uint32 i = 8, k = n;

    if(!fname_cache[n][0])
      continue;

    any = 1;

    do
    {
      num[--i] = '0' + (k % 10);
      k /= 10;
    } while(k);

    memcpy(&fname_buf[l], &num[i], 8 - i);
    l += 8 - i;
    fname_buf[l++] = ';';
    k = fname_len(fname_cache[n]);
    memcpy(&fname_buf[l], fname_cache[n], k);
    l += k;
    fname_buf[l++] = '\r';
    fname_buf[l++] = '\n';
  }

  //No names left: no file
  if(!any)
  {
    f_unlink(path);
    return;
  }

  if(f_open(&fname_fp, path, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK)
  {
    f_write(&fname_fp, fname_buf, l, 0);
    f_close(&fname_fp);
  }
}

//names.txt of a type into dst[0 .. maxn - 1] (index = file number)
static void fname_read_list(uint32 type, char (*dst)[FILE_NAME_MAX + 1], uint32 maxn)
{
  char   path[40];
  UINT   br = 0;
  char  *p;
  uint32 n;

  memset(dst, 0, maxn * (FILE_NAME_MAX + 1));
  fname_list_path(path, type);

  if(f_open(&fname_fp, path, FA_READ) != FR_OK)
    return;

  f_read(&fname_fp, fname_buf, sizeof(fname_buf) - 1, &br);
  f_close(&fname_fp);
  fname_buf[br] = 0;

  for(p = fname_buf; *p; )
  {
    while((*p == ' ') || (*p == '\t'))
      p++;

    if((*p >= '0') && (*p <= '9'))
    {
      for(n = 0; (*p >= '0') && (*p <= '9'); p++)
        n = (n * 10) + (*p - '0');

      if((*p == ';') && (n > 0) && (n < maxn))
      {
        char   t[FILE_NAME_MAX + 2];
        uint32 k = 0;

        for(p++; *p && (*p != '\r') && (*p != '\n'); p++)
        {
          if(k <= FILE_NAME_MAX)
            t[k++] = *p;
        }

        t[(k > FILE_NAME_MAX) ? FILE_NAME_MAX : k] = 0;
        fname_clean(dst[n], t);
      }
    }

    //Next line
    while(*p && (*p != '\n'))
      p++;

    if(*p)
      p++;
  }
}

static void fname_load(uint32 type)
{
  if(fname_type == (int32)type)
    return;

  scope_names_flush();

  fname_type  = (int32)type;
  fname_dirty = 0;

  fname_read_list(type, fname_cache, VIEW_MAX_ITEMS);
}

//The names of the REF files 1 .. 8 in their own small list: the scope screen draws them every pass, also while the
//list of another type is loaded
static char  fname_ref[9][FILE_NAME_MAX + 1];

const char *scope_ref_file_name(uint32 n)
{
  if((n < 1) || (n > 8))
    return(0);

  if(!fname_ref_valid)
  {
    //The changes of the REF list on the card first
    if(fname_type == VIEW_TYPE_REF)
      scope_names_flush();

    fname_read_list(VIEW_TYPE_REF, fname_ref, 9);
    fname_ref_valid = 1;
  }

  return(fname_ref[n][0] ? fname_ref[n] : 0);
}

void scope_ref_names_invalidate(void)
{
  fname_ref_valid = 0;
}

//The name of a file, 0 when it has none
const char *scope_name_get(uint32 type, uint32 number)
{
  if((type >= VIEW_MAX_TYPES) || (number == 0) || (number >= VIEW_MAX_ITEMS))
    return(0);

  fname_load(type);

  return(fname_cache[number][0] ? fname_cache[number] : 0);
}

//Set (an empty name clears it) in the list only; names.txt is written with the thumbnail file or scope_names_flush
void scope_name_put(uint32 type, uint32 number, const char *name)
{
  char t[FILE_NAME_MAX + 1];

  if((type >= VIEW_MAX_TYPES) || (number == 0) || (number >= VIEW_MAX_ITEMS))
    return;

  fname_load(type);
  fname_clean(t, name ? name : "");

  //(strcmp may not be linked: compare here)
  {
    uint32 i = 0;

    while(t[i] && (t[i] == fname_cache[number][i]))
      i++;

    if(t[i] == fname_cache[number][i])
      return;
  }

  {
    strcpy(fname_cache[number], t);
    fname_dirty = 1;
  }
}

//The name into the file itself (empty: removed). FR_OK when written
static uint32 fname_file_write(uint32 type, uint32 number, const char *name)
{
  char   path[40];
  uint32 result, i, oldsum = 0, newsum = 0, l = fname_len(name);

  if((type != VIEW_TYPE_WAVEFORM) && (type != VIEW_TYPE_REF) && (type != VIEW_TYPE_BODE) && (type != VIEW_TYPE_SPECTRUM))
    return(FR_OK);

  scope_file_path(path, type, number);

  if((result = f_open(&fname_fp, path, FA_READ | FA_WRITE)) != FR_OK)
    return(result);

  if((type == VIEW_TYPE_WAVEFORM) || (type == VIEW_TYPE_REF))
  {
    //The setup words, the name words replaced, the wave checksum (word 0 = sum of words 1..239 and samples) corrected
    if((result = f_read(&fname_fp, fname_hdr, sizeof(fname_hdr), 0)) == FR_OK)
    {
      for(i = FNAME_WORD; i < VIEW_NUMBER_OF_SETTINGS; i++)
      {
        oldsum += fname_hdr[i];
        fname_hdr[i] = 0;
      }

      if(l)
      {
        fname_hdr[FNAME_WORD] = FNAME_MAGIC;
        memcpy(&fname_hdr[FNAME_WORD + 1], name, (l < ((VIEW_NUMBER_OF_SETTINGS - FNAME_WORD - 1) * 4)) ? l : ((VIEW_NUMBER_OF_SETTINGS - FNAME_WORD - 1) * 4) - 1);
      }

      for(i = FNAME_WORD; i < VIEW_NUMBER_OF_SETTINGS; i++)
        newsum += fname_hdr[i];

      if(type == VIEW_TYPE_WAVEFORM)
        fname_hdr[0] = fname_hdr[0] - oldsum + newsum;

      if((result = f_lseek(&fname_fp, 0)) == FR_OK)
        result = f_write(&fname_fp, fname_hdr, sizeof(fname_hdr), 0);
    }
  }
  else
  {
    //The data end: before an existing name block
    uint32 size = f_size(&fname_fp), data = size;
    uint8  blk[FNAME_TRAILER];

    if(size >= (FNAME_TRAILER + 16))
    {
      if(((result = f_lseek(&fname_fp, size - FNAME_TRAILER)) == FR_OK) && ((result = f_read(&fname_fp, blk, FNAME_TRAILER, 0)) == FR_OK))
      {
        if(*(uint32 *)blk == FNAME_MAGIC)
          data = size - FNAME_TRAILER;
      }
    }

    if((result = f_lseek(&fname_fp, data)) == FR_OK)
    {
      if(l)
      {
        memset(blk, 0, sizeof(blk));
        *(uint32 *)blk = FNAME_MAGIC;
        memcpy(&blk[4], name, (l < (FNAME_TRAILER - 5)) ? l : (FNAME_TRAILER - 5));
        result = f_write(&fname_fp, blk, FNAME_TRAILER, 0);
      }

      if(result == FR_OK)
        result = f_truncate(&fname_fp);
    }
  }

  f_close(&fname_fp);
  return(result);
}

//The name written in the file (for a file whose names.txt entry is missing, e.g. copied from another card)
static uint32 fname_file_read(uint32 type, uint32 number, char *out)
{
  char   path[40];
  uint32 ok = 0;

  out[0] = 0;

  if((type != VIEW_TYPE_WAVEFORM) && (type != VIEW_TYPE_REF) && (type != VIEW_TYPE_BODE) && (type != VIEW_TYPE_SPECTRUM))
    return(0);

  scope_file_path(path, type, number);

  if(f_open(&fname_fp, path, FA_READ) != FR_OK)
    return(0);

  if((type == VIEW_TYPE_WAVEFORM) || (type == VIEW_TYPE_REF))
  {
    if(f_read(&fname_fp, fname_hdr, sizeof(fname_hdr), 0) == FR_OK)
    {
      if(fname_hdr[FNAME_WORD] == FNAME_MAGIC)
      {
        char t[FILE_NAME_MAX + 1];

        memcpy(t, &fname_hdr[FNAME_WORD + 1], FILE_NAME_MAX);
        t[FILE_NAME_MAX] = 0;
        fname_clean(out, t);
        ok = (out[0] != 0);
      }
    }
  }
  else
  {
    uint32 size = f_size(&fname_fp);
    uint8  blk[FNAME_TRAILER];

    if((size >= (FNAME_TRAILER + 16)) && (f_lseek(&fname_fp, size - FNAME_TRAILER) == FR_OK) &&
       (f_read(&fname_fp, blk, FNAME_TRAILER, 0) == FR_OK) && (*(uint32 *)blk == FNAME_MAGIC))
    {
      blk[FNAME_TRAILER - 1] = 0;
      fname_clean(out, (char *)&blk[4]);
      ok = (out[0] != 0);
    }
  }

  f_close(&fname_fp);
  return(ok);
}

//A new name of a file: names.txt and the file itself
uint32 scope_name_change(uint32 type, uint32 number, const char *name)
{
  scope_name_put(type, number, name);
  scope_names_flush();

  return(fname_file_write(type, number, scope_name_get(type, number) ? scope_name_get(type, number) : ""));
}

//A file without an entry in names.txt that has a name in it gets the entry (the viewer and Export call it)
void scope_name_adopt(uint32 type, uint32 number)
{
  char t[FILE_NAME_MAX + 1];

  if(scope_name_get(type, number))
    return;

  if(fname_file_read(type, number, t))
  {
    scope_name_put(type, number, t);
    scope_names_flush();
  }
}

//The number of a list entry from its file name ("\waveforms\17.wav")
uint32 scope_thumb_number(PTHUMBNAILDATA t)
{
  const char *p, *s = (const char *)t->filename;
  uint32 n = 0;

  for(p = s; *p; p++)
  {
    if(*p == '\\')
      s = p + 1;
  }

  while((*s >= '0') && (*s <= '9'))
    n = (n * 10) + (*s++ - '0');

  return(n);
}

//The time stamp of a list entry as "2026.12.13-07:15:00" (decodethumbnailfilename), 0 without one
static const char *fname_thumb_time(PTHUMBNAILDATA t)
{
  const char *p;

  decodethumbnailfilename(t->filename);

  for(p = (const char *)filenameRTC; *p; p++)
  {
    if(*p == ' ')
      return(p + 1);
  }

  return(0);
}

//The text shown for a list entry: its name or the file part ("17.wav"), with the time stamp when the clock is on. maxw
//> 0: the name shortened ("~") to fit maxw pixels in the current font (fixed8: font_0, 8 pixels per character)
void scope_file_show_name(char *out, PTHUMBNAILDATA t, uint32 type, int32 maxw, uint32 fixed8)
{
  const char *name = scope_name_get(type, scope_thumb_number(t));
  const char *tm   = onoffRTC ? fname_thumb_time(t) : 0;
  const char *p, *base = (const char *)t->filename;
  char        tt[24];
  uint32      bl, k, w;

  for(p = base; *p; p++)
  {
    if(*p == '\\')
      base = p + 1;
  }

  if(name)
    base = name;

  //The time stamp is in filenameRTC: keep a copy
  tt[0] = 0;

  if(tm)
  {
    for(k = 0; tm[k] && (k < (sizeof(tt) - 1)); k++)
      tt[k] = tm[k];

    tt[k] = 0;
  }

  bl = fname_len(base);

  for(k = bl; ; k--)
  {
    memcpy(out, base, k);
    out[k] = 0;

    if(k < bl)
      my_strcat(out, "~");

    if(tt[0])
    {
      my_strcat(out, " ");
      my_strcat(out, tt);
    }

    if((maxw <= 0) || (k <= 1))
      break;

    w = fixed8 ? (fname_len(out) * 8) : scope_text_width(out);

    if((int32)w <= maxw)
      break;
  }
}

//The tag of a picture and the name in the waveform viewer: right aligned, ending at x 698, row 70 (font_0); the area
//is remembered for a tap (the waveform viewer opens the name keyboard)
static int32 fname_tag_x0 = 0;

void scope_draw_file_tag(PTHUMBNAILDATA t, uint32 type)
{
  char   s[64];
  int32  w, x;

  scope_file_show_name(s, t, type, 698 - 300, 1);

  w = (int32)fname_len(s) * 8;
  x = 698 - w;

  if(x < 300)
    x = 300;

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(x - 3, 70, w + 3, 15);
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_0);
  display_text(x, 70, s);

  fname_tag_x0 = x - 3;
}

//A tap on the name in the waveform viewer (with some room for the finger)
uint32 scope_file_tag_hit(int32 x, int32 y)
{
  return(fname_tag_x0 && (x >= (fname_tag_x0 - 10)) && (x <= 712) && (y >= 58) && (y <= 98));
}

//The full screen keyboard for a name; the screen kept in displaybuffer4 and put back. 1 when Save was touched
static uint32 fname_keyboard(const char *title, char *text)
{
  uint32 r;

  memcpy(displaybuffer4, maindisplaybuffer, sizeof(displaybuffer4));

  scope_kb_allow_empty = 1;
  r = scope_text_keyboard(title, text, FILE_NAME_MAX);
  scope_kb_allow_empty = 0;

  memcpy(maindisplaybuffer, displaybuffer4, sizeof(displaybuffer4));
  display_set_screen_buffer((uint16 *)maindisplaybuffer);

  return(r);
}

//Name of a saved file (Name buttons, a tap on the name in the waveform viewer, Export with one file): 1 when changed
uint32 scope_name_edit(uint32 type, uint32 number)
{
  char        t[FILE_NAME_MAX + 2], title[72], path[40];
  const char *n;
  uint32      r;

  if((type >= VIEW_MAX_TYPES) || (number == 0) || (number >= VIEW_MAX_ITEMS))
    return(0);

  scope_name_adopt(type, number);
  n = scope_name_get(type, number);
  my_strcpy(t, n ? n : "");

  scope_file_path(path, type, number);
  my_strcpy(title, "Name of ");
  my_strcat(title, &path[view_file_path[type].length]);
  my_strcat(title, " (up to 24 characters, empty = none)");

  if(!fname_keyboard(title, t))
    return(0);

  r = scope_name_change(type, number, t);

  if(r != FR_OK)
    scope_msg_box_c("The name could not be written into the file", "names.txt has it", RED_COLOR, YELLOW_COLOR);

  return(1);
}

//A box with a title, a line and up to 5 buttons in a row (disabled ones grey); the screen under it in displaybuffer3.
//Returns the index of the touched button. v1.01i3: fills = the colour of each button (0: blue grey), the text black on
//a light colour (yellow, orange, light green) and white on the others
static uint32 fname_btn_text(uint32 fill)
{
  uint32 r = (fill >> 16) & 0xFF, g = (fill >> 8) & 0xFF, b = fill & 0xFF;

  return((((r * 3) + (g * 6) + b) > 1500) ? BLACK_COLOR : WHITE_COLOR);
}

int32 scope_button_box(const char *title, const char *line, const char **labels, const uint8 *enabled, uint32 n, uint32 frame, const uint32 *fills)
{
  int32  tw1, tw2, w, h, x, y, bw = 0, bh = 40, gap = 12, k, bx, rw;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_font(&font_3);

  for(k = 0; k < (int32)n; k++)
  {
    int32 t = (int32)scope_text_width(labels[k]) + 30;

    if(t > bw)
      bw = t;
  }

  rw  = ((int32)n * bw) + (((int32)n - 1) * gap);
  tw1 = (int32)scope_text_width(title);
  tw2 = (line && line[0]) ? (int32)scope_text_width(line) : 0;
  w   = (tw1 > tw2) ? tw1 : tw2;

  if(w < rw)
    w = rw;

  w += 48;

  if(w > 790)
  {
    w  = 790;
    bw = (742 - (((int32)n - 1) * gap)) / (int32)n;
    rw = ((int32)n * bw) + (((int32)n - 1) * gap);
  }

  h = 24 + 18 + (tw2 ? 28 : 0) + 20 + bh + 24;
  x = 400 - (w / 2);
  y = 240 - (h / 2);

  display_set_destination_buffer(displaybuffer3);
  display_copy_rect_from_screen(x, y, w + 1, h + 1);

  display_set_fg_color(DARKGREY_COLOR);
  display_fill_rounded_rect(x, y, w, h, 8);
  display_set_fg_color(frame);
  display_draw_rounded_rect(x, y, w, h, 8);
  display_draw_rounded_rect(x + 1, y + 1, w - 2, h - 2, 7);

  display_set_fg_color(WHITE_COLOR);
  display_text(x + ((w - tw1) / 2), y + 24, (int8 *)title);

  if(tw2)
  {
    display_set_fg_color(YELLOW_COLOR);
    display_text(x + ((w - tw2) / 2), y + 52, (int8 *)line);
  }

  bx = x + ((w - rw) / 2);

  for(k = 0; k < (int32)n; k++)
  {
    uint32 en   = (!enabled || enabled[k]);
    uint32 fill = (fills && fills[k]) ? fills[k] : 0x00305870;     //v1.01i3

    display_set_fg_color(en ? fill : 0x00303030);
    display_fill_rounded_rect(bx + (k * (bw + gap)), y + h - 24 - bh, bw, bh, 4);
    display_set_fg_color(en ? fname_btn_text(fill) : 0x00707070);
    display_text(bx + (k * (bw + gap)) + ((bw - (int32)scope_text_width(labels[k])) / 2), y + h - 24 - bh + 11, (int8 *)labels[k]);
  }

  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch || ((int32)ytouch < (y + h - 30 - bh)) || ((int32)ytouch >= (y + h - 18)))
      continue;

    for(k = 0; k < (int32)n; k++)
    {
      int32 b0 = bx + (k * (bw + gap));

      if(((int32)xtouch >= (b0 - 4)) && ((int32)xtouch < (b0 + bw + 4)) && (!enabled || enabled[k]))
      {
        tp_i2c_wait_for_touch_release();

        display_set_source_buffer(displaybuffer3);
        display_set_screen_buffer((uint16 *)maindisplaybuffer);
        display_copy_rect_to_screen(x, y, w + 1, h + 1);
        return(k);
      }
    }
  }
}

//Settings > Files & USB > Saving "Ask for a name on SAVE": before SAVE WAVE / SAVE PICTURE (the window is gone before
//a picture is taken). Both choices save the file; Name... opens the keyboard (Cancel there = no name)
void scope_save_ask_name(const char *what)
{
  static const char *labels[2] = { "Save as is", "Name..." };
  static const uint32 fills[2]  = { 0x00208040, 0x002070D0 };     //v1.01i3: green, blue
  char t[FILE_NAME_MAX + 2];

  save_pending_label[0] = 0;

  if(!save_ask_name)
    return;

  if(scope_button_box(what, "Save the file as it is or give it a name?", labels, 0, 2, 0x0060A0FF, fills) != 1)
    return;

  t[0] = 0;

  if(fname_keyboard("Name of the new file (up to 24 characters, empty = none)", t))
    fname_clean(save_pending_label, t);
}

//After a file was saved with a name: into the file too
void scope_save_name_to_file(uint32 type, uint32 number)
{
  if(save_pending_label[0])
    fname_file_write(type, number, save_pending_label);
}

//==================================================================================================================================
//v1.01i1: Export (file list, button under Return): the selected files (Select all: the whole list) as CSV and / or as a
//copy named "17_<name>_2026-12-13_07-15.<ext>" (the time stamp of the list when it has one) in \export\<folder>\, for a
//PC. The scope does not read \export\. One selected file: Name... gives it a name.

//A name as a file name part: characters FAT does not allow become '_', no spaces or dots at the end
void scope_export_file_part(char *d, const char *s)
{
  uint32 n = 0;

  while(*s && (n < FILE_NAME_MAX))
  {
    char c = *s++;

    if((c == '\\') || (c == '/') || (c == ':') || (c == '*') || (c == '?') || (c == '"') || (c == '<') || (c == '>') || (c == '|') || (c < 0x20))
      c = '_';

    d[n++] = c;
  }

  while(n && ((d[n - 1] == ' ') || (d[n - 1] == '.')))
    n--;

  d[n] = 0;
}

//"\export\waveforms" (no backslash at the end)
static void fexp_dir(char *d, uint32 type)
{
  my_strcpy(d, "\\export");
  memcpy(&d[7], view_file_path[type].name, view_file_path[type].length - 1);
  d[7 + view_file_path[type].length - 1] = 0;
}

//"\export\waveforms\17_name_2026-12-13_07-15" (without extension)
static void fexp_base(char *d, uint32 type, uint32 index)
{
  PTHUMBNAILDATA t = &viewthumbnaildata[index];
  uint32 number = viewfilenumberdata[index], i = 8, l;
  const char *name;
  const char *ts;
  char   b[8];

  fexp_dir(d, type);
  l = fname_len(d);
  d[l++] = '\\';

  do
  {
    b[--i] = '0' + (number % 10);
    number /= 10;
  } while(number);

  memcpy(&d[l], &b[i], 8 - i);
  l += 8 - i;
  d[l] = 0;

  scope_name_adopt(type, viewfilenumberdata[index]);
  name = scope_name_get(type, viewfilenumberdata[index]);

  if(name)
  {
    d[l++] = '_';
    scope_export_file_part(&d[l], name);
    l = fname_len(d);
  }

  //The time stamp after the 0 of the file name: "261213-071500" -> "_2026-12-13_07-15"
  for(ts = (const char *)t->filename; *ts; ts++);
  ts++;

  if((ts < ((const char *)t->filename + sizeof(t->filename) - 12)) && (ts[0] >= '0') && (ts[0] <= '9') && (ts[6] == '-'))
  {
    d[l++] = '_';  d[l++] = '2';    d[l++] = '0';    d[l++] = ts[0];  d[l++] = ts[1];
    d[l++] = '-';  d[l++] = ts[2];  d[l++] = ts[3];  d[l++] = '-';    d[l++] = ts[4];  d[l++] = ts[5];
    d[l++] = '_';  d[l++] = ts[7];  d[l++] = ts[8];  d[l++] = '-';    d[l++] = ts[9];  d[l++] = ts[10];
    d[l] = 0;
  }
}

static uint32 fexp_copy(const char *src, const char *dst)
{
  static uint8 buf[8192];
  FIL    fs, fd;
  UINT   br, bw;
  uint32 result;

  if((result = f_open(&fs, src, FA_READ)) != FR_OK)
    return(result);

  if((result = f_open(&fd, dst, FA_CREATE_ALWAYS | FA_WRITE)) != FR_OK)
  {
    f_close(&fs);
    return(result);
  }

  while(1)
  {
    br = 0;

    if((result = f_read(&fs, buf, sizeof(buf), &br)) != FR_OK)
      break;

    if(br == 0)
      break;

    bw = 0;

    if(((result = f_write(&fd, buf, br, &bw)) != FR_OK) || (bw != br))
    {
      if(result == FR_OK)
        result = FR_DENIED;     //disk full

      break;
    }
  }

  f_close(&fd);
  f_close(&fs);

  if(result != FR_OK)
    f_unlink(dst);

  return(result);
}

//A saved waveform into the settings and trace buffers (as scope_load_trace_data, without the screen)
static uint32 fexp_load_wave(const char *path)
{
  uint32 result;

  acal_frac_clear();

  if((result = f_open(&viewfp, path, FA_READ)) != FR_OK)
    return(result);

  if((result = f_read(&viewfp, (uint8 *)viewfilesetupdata, sizeof(viewfilesetupdata), 0)) == FR_OK)
  {
    scope_restore_setup_from_file();

    if(viewfilesetupdata[1] != WAVEFORM_FILE_VERSION)
      result = FR_INT_ERR;
    else if((scope_wave_samples_apply(f_size(&viewfp)), 1) &&     //v1.01k0: the CSV with the file's record length
            ((result = f_read(&viewfp, (uint8 *)channel1tracebuffer, SAMPLE_COUNT, 0)) == FR_OK) &&
            ((result = f_read(&viewfp, (uint8 *)channel2tracebuffer, SAMPLE_COUNT, 0)) == FR_OK))
    {
      if(scope_check_waveform_file() != 0)
        result = FR_INT_ERR;
    }
  }

  f_close(&viewfp);
  return(result);
}

void scope_export_selected(void)
{
  static uint16 sel[VIEW_MAX_ITEMS];
  static const char *labels[5] = { "To CSV", "Copy with name", "Both", "Name...", "Cancel" };
  //v1.01i3: CSV green, Copy blue, Both orange, Name... yellow, Cancel red (white text as Close)
  static const uint32 fills[5]  = { 0x00208040, 0x002070D0, 0x00FF8000, 0x00E0C000, 0x00A03030 };
  uint8  en[5];
  uint32 type = viewtype, n = 0, i, k, docopy, docsv, ok = 0, bad = 0;
  uint64 need = 0, freeb;
  DWORD  clst = 0;
  FATFS *fs;
  FILINFO fno;
  char   title[64], dir[40], src[40], base[96], dst[104], res[64], num[12];
  int32  c;
  uint16 exp_total, exp_trig;     //v1.01k0

  if(viewselectmode == VIEW_SELECT_ALL)
  {
    for(i = 0; i < viewavailableitems; i++)
      sel[n++] = (uint16)i;
  }
  else
  {
    for(i = 0; i < viewitemsonpage; i++)
    {
      if(viewitemselected[i] == VIEW_ITEM_SELECTED_DISPLAYED)
        sel[n++] = (uint16)(i + (viewpage * VIEW_ITEMS_PER_PAGE));
    }
  }

  if(n == 0)
    return;

  en[0] = en[2] = ((type == VIEW_TYPE_WAVEFORM) || (type == VIEW_TYPE_BODE) || (type == VIEW_TYPE_SPECTRUM));
  en[1] = 1;
  en[3] = (n == 1);
  en[4] = 1;

  fexp_dir(dir, type);
  my_strcpy(title, "EXPORT ");
  num[0] = 0;
  {
    uint32 v = n, j = 11;

    num[11] = 0;

    do
    {
      num[--j] = '0' + (v % 10);
      v /= 10;
    } while(v);

    my_strcat(title, &num[j]);
  }
  my_strcat(title, (n == 1) ? " file to " : " files to ");
  my_strcat(title, dir);

  c = scope_button_box(title, "CSV: the values for a PC.   Copy: the file with its name and time.", labels, en, 5, 0x0060A0FF, fills);

  if(c == 4)
    return;

  if(c == 3)
  {
    scope_name_edit(type, viewfilenumberdata[sel[0]]);
    return;
  }

  docsv  = ((c == 0) || (c == 2));
  docopy = ((c == 1) || (c == 2));

  //Room on the card: the copies and an estimate of the CSV files
  for(k = 0; k < n; k++)
  {
    if(docopy)
    {
      scope_file_path(src, type, viewfilenumberdata[sel[k]]);

      if(f_stat(src, &fno) == FR_OK)
        need += fno.fsize;
    }

    if(docsv)
      need += (type == VIEW_TYPE_WAVEFORM) ? 400000 : (type == VIEW_TYPE_SPECTRUM) ? 120000 : 12000;
  }

  if((f_getfree("0", &clst, &fs) != FR_OK) || (fs == 0))
    freeb = 0;
  else
    freeb = (uint64)clst * fs->csize * 512;

  if((need + 65536) > freeb)
  {
    scope_msg_box_c("Not enough free space on the SD card", "Nothing was exported", RED_COLOR, YELLOW_COLOR);
    return;
  }

  f_mkdir("\\export");
  f_mkdir(dir);

  //The waveform CSV loads each file into the settings: they are put back after
  if(docsv && (type == VIEW_TYPE_WAVEFORM))
    scope_save_setup(&savedscopesettings2);

  //v1.01k0: the record length is not in the settings: kept here too (a waveform viewed before keeps its length)
  exp_total = fpgasettings.totalsamples;
  exp_trig  = fpgasettings.settriggerpoint;

  scope_busy_buffer(displaybuffer4);
  scope_busy_open("EXPORT", "Exporting...", 0x0060A0FF);

  for(k = 0; k < n; k++)
  {
    uint32 e = 0;

    scope_busy_progress(k, n);

    scope_file_path(src, type, viewfilenumberdata[sel[k]]);
    fexp_base(base, type, sel[k]);

    if(docopy)
    {
      my_strcpy(dst, base);
      my_strcat(dst, view_file_extension[type]);

      if(fexp_copy(src, dst) != FR_OK)
        e = 1;
    }

    if(docsv)
    {
      uint32 r;

      my_strcpy(dst, base);
      my_strcat(dst, ".csv");
      csv_name_override = dst;

      if(type == VIEW_TYPE_WAVEFORM)
      {
        roll_file_count = 0;
        roll_file_view  = 0;

        r = fexp_load_wave(src);

        if(r == FR_OK)
          r = scope_csv_write_waveform();
      }
      else if(type == VIEW_TYPE_BODE)
        r = bode_export_csv(src);
      else
        r = spectrum_export_csv(src);

      csv_name_override = 0;

      if(r != FR_OK)
        e = 1;
    }

    if(e)
      bad++;
    else
      ok++;
  }

  scope_busy_progress(n, n);

  if(docsv && (type == VIEW_TYPE_WAVEFORM))
    scope_restore_setup(&savedscopesettings2);

  //v1.01k0
  fpgasettings.totalsamples    = exp_total;
  fpgasettings.settriggerpoint = exp_trig;

  {
    uint32 v = ok, j = 11;

    num[11] = 0;

    do
    {
      num[--j] = '0' + (v % 10);
      v /= 10;
    } while(v);

    my_strcpy(res, &num[j]);
  }

  my_strcat(res, (ok == 1) ? " file exported to " : " files exported to ");
  my_strcat(res, dir);

  if(bad)
  {
    uint32 v = bad, j = 11;

    num[11] = 0;

    do
    {
      num[--j] = '0' + (v % 10);
      v /= 10;
    } while(v);

    my_strcat(res, ", failed: ");
    my_strcat(res, &num[j]);
  }

  scope_busy_done(res, bad ? RED_COLOR : GREEN_COLOR);
}
