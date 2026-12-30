//----------------------------------------------------------------------------------------------------------------------------------

//Scan the touch panel

//Main state is displaying the scope data

//On touch the first action is to see where the touch is, so an array of boxes might be needed
//Difficulty lies in when a trace or cursor is selected.

//----------------------------------------------------------------------------------------------------------------------------------

#include "statemachine.h"
#include "brick_bounce.h"   //v1.01h5
#include "touchpanel.h"
#include "timer.h"
#include "fpga_control.h"
#include "sd_card_interface.h"
#include "scope_functions.h"
#include "spectrum.h"
#include "bode.h"
#include "power_and_battery.h"
#include "display_lib.h"
#include "DS3231.h"
#include "menu.h"
#include "test.h"

#include  "ref_and_math.h"
#include "generator.h"
#include "PC_interface.h"
#include "logic_analyzer.h"   //v1.01i9

#include "variables.h"
#include <string.h>     //v1.01m4: memcpy (screen copy for the settings opened from the diagnostics)

void usb_device_apply_mode(void);     //v1.01m3: usb_interface.c (USB-Serial mode at once)

//----------------------------------------------------------------------------------------------------------------------------------
//touch handler

void touch_handler(void)
{
  //Check on touch state
  if(touchstate == TOUCH_STATE_INACTIVE)
  {
    //No touch yet so scan for it
    scan_for_touch();

    //When movement of object initiated previous settings need to be saved for updating
    if(touchstate)
    {
      //v1.01k0: a trace dragged up / down (CH1, CH2, X-Y) or left / right (dragging the screen or the bar below) shows
      //neither the trigger level line nor its voltage; the T pointer itself (drag, tap) and 50 % show them as before
      if((((touchstate & TOUCH_STATE_MASK) == TOUCH_STATE_X_Y_MODE) || ((touchstate & TOUCH_STATE_MASK) == TOUCH_STATE_MOVE_CHANNEL_1) ||
          ((touchstate & TOUCH_STATE_MASK) == TOUCH_STATE_MOVE_CHANNEL_2) || (touchstate & TOUCH_STATE_MOVE_TRIGGER_POINT)) &&
         ((touchstate & TOUCH_STATE_MASK) != TOUCH_STATE_MOVE_TRIGGER_LEVEL))
      {
        trig_line_hidden = 1;
        scope_trigger_text_hide();
      }

      //Check if the trigger point position can be moved
      if(touchstate & TOUCH_STATE_MOVE_TRIGGER_POINT)
      {
        //Save the current position for it
        previous_trigger_point_position = scopesettings.triggerhorizontalposition;
      }

      //Save the data for the selected object
      switch(touchstate & TOUCH_STATE_MASK)
      {
        case TOUCH_STATE_X_Y_MODE:
          previous_channel_1_offset = scopesettings.channel1.traceposition;
          previous_channel_2_offset = scopesettings.channel2.traceposition;
          break;

        case TOUCH_STATE_MOVE_CHANNEL_1:
          previous_channel_1_offset = scopesettings.channel1.traceposition;

          //Check if trigger on this channel and if so save it's current offset
          if(scopesettings.triggerchannel == 0)
          {
            previous_trigger_level_offset = scopesettings.triggerverticalposition;
          }
          break;

        case TOUCH_STATE_MOVE_CHANNEL_2:
          previous_channel_2_offset = scopesettings.channel2.traceposition;

          //Check if trigger on this channel and if so save it's current offset
          if(scopesettings.triggerchannel)
          {
            previous_trigger_level_offset = scopesettings.triggerverticalposition;
          }
          break;

        case TOUCH_STATE_MOVE_TRIGGER_LEVEL:
          previous_trigger_level_offset = scopesettings.triggerverticalposition;

          //v1.01i1: a tap on the T pointer shows the level line and its voltage (while touched and 1.5 s after)
          scope_trigger_text_show();
          break;

        case TOUCH_STATE_MOVE_TIME_CURSOR_LEFT:
          previous_left_time_cursor_position = scopesettings.timecursor1position;
          //for lock move cursors
          if(scopesettings.lockcursors) previous_right_time_cursor_position = scopesettings.timecursor2position;
          break;

        case TOUCH_STATE_MOVE_TIME_CURSOR_RIGHT:
          previous_right_time_cursor_position = scopesettings.timecursor2position;
          break;

        case TOUCH_STATE_MOVE_VOLT_CURSOR_TOP:
          previous_top_volt_cursor_position = scopesettings.voltcursor1position;
          //for lock move cursors
          //if(scopesettings.lockcursors) previous_bottom_volt_cursor_position = scopesettings.voltcursor2position; 
          break;

        case TOUCH_STATE_MOVE_VOLT_CURSOR_BOTTOM:
          previous_bottom_volt_cursor_position = scopesettings.voltcursor2position;
          //for lock move cursors
          if(scopesettings.lockcursors) previous_top_volt_cursor_position = scopesettings.voltcursor1position;
          break;
          
        case TOUCH_STATE_MOVE_REF1:
          previous_ch_ref1_position = scopesettings.ch_ref1.traceposition;
          break;
          
        case TOUCH_STATE_MOVE_REF2:
          previous_ch_ref2_position = scopesettings.ch_ref2.traceposition;
          break;
          
        case TOUCH_STATE_MOVE_REF3:
          previous_ch_ref3_position = scopesettings.ch_ref3.traceposition;
          break;
          
        case TOUCH_STATE_MOVE_REF4:
          previous_ch_ref4_position = scopesettings.ch_ref4.traceposition;
          break;
          
        case TOUCH_STATE_MOVE_REF5:
          previous_ch_ref5_position = scopesettings.ch_ref5.traceposition;
          break;
          
        case TOUCH_STATE_MOVE_REF6:
          previous_ch_ref6_position = scopesettings.ch_ref6.traceposition;
          break;
          
        case TOUCH_STATE_MOVE_REF7:
          previous_ch_ref7_position = scopesettings.ch_ref7.traceposition;
          break;
          
        case TOUCH_STATE_MOVE_REF8:
          previous_ch_ref8_position = scopesettings.ch_ref8.traceposition;
          break;
      }
    }
  }
  else
  {
    //At this point the movement of the traces, cursors and pointers is handled
    //Read the touch panel status to get a new position or be done
    tp_i2c_read_status();
    
    //When no longer touched reset and quit
    if(havetouch == 0)
    {
      //Signal done with moving
      touchstate = TOUCH_STATE_INACTIVE;

      //v1.01k0: the trace drag is over (the level text time already ended at its start)
      trig_line_hidden = 0;

      //That's it for now
      return;
    }

    //Slow things down a bit. This is not a proper solution but will do for now
    //timer0_delay(50);  //before 0.26v4

    //Check if the trigger point position can be moved
    //v1.00z1: not in the logger roll (no trigger position there)
    if((touchstate & TOUCH_STATE_MOVE_TRIGGER_POINT) && !scope_roll_ui())
    {
      //Move the trigger point position
      move_trigger_point_position();
    }

    //Handle the selected object
    switch(touchstate & TOUCH_STATE_MASK)
    {
      case TOUCH_STATE_X_Y_MODE:
        change_channel_1_offset();
        change_channel_2_offset();
        break;

      case TOUCH_STATE_MOVE_CHANNEL_1:
        if(scopesettings.channel1.enable) change_channel_1_offset();

        //Check if trigger on this channel and if so move it accordingly
        if(scopesettings.triggerchannel == 0)
        {
          change_trigger_level_offset();
        }
        break;

      case TOUCH_STATE_MOVE_CHANNEL_2:
        if(scopesettings.channel2.enable) change_channel_2_offset();

        //Check if trigger on this channel and if so move it accordingly
        if(scopesettings.triggerchannel)
        {
          change_trigger_level_offset();
        }
        break;

      case TOUCH_STATE_MOVE_TRIGGER_LEVEL:
        //not move trigger level in waveform mode
        if(!scopesettings.waveviewmode) change_trigger_level_offset();
        break;

      case TOUCH_STATE_MOVE_TIME_CURSOR_LEFT:
        move_left_time_cursor_position();
        //for lock cursors
        if(scopesettings.lockcursors) move_right_time_cursor_position();
        break;

      case TOUCH_STATE_MOVE_TIME_CURSOR_RIGHT:
        move_right_time_cursor_position();
        break;

      case TOUCH_STATE_MOVE_VOLT_CURSOR_TOP:
        move_top_volt_cursor_position();
        //for lock cursors
        //if(scopesettings.lockcursors) move_bottom_volt_cursor_position();
        break;

      case TOUCH_STATE_MOVE_VOLT_CURSOR_BOTTOM:
        move_bottom_volt_cursor_position();
        //for lock cursors
        if(scopesettings.lockcursors) move_top_volt_cursor_position();
        break;
        
      case TOUCH_STATE_MOVE_REF1:
        if(scopesettings.ref1) move_ref1_position();
        break;  
        
      case TOUCH_STATE_MOVE_REF2:
        if(scopesettings.ref2) move_ref2_position();
        break;
        
      case TOUCH_STATE_MOVE_REF3:
        if(scopesettings.ref3) move_ref3_position();
        break;
        
      case TOUCH_STATE_MOVE_REF4:
        if(scopesettings.ref4) move_ref4_position();
        break;
        
      case TOUCH_STATE_MOVE_REF5:
        if(scopesettings.ref5) move_ref5_position();
        break;
        
      case TOUCH_STATE_MOVE_REF6:
        if(scopesettings.ref6) move_ref6_position();
        break;
        
      case TOUCH_STATE_MOVE_REF7:
        if(scopesettings.ref7) move_ref7_position();
        break;
        
      case TOUCH_STATE_MOVE_REF8:
        if(scopesettings.ref8) move_ref8_position();
        break;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//Top menu bar ranges from 0,0 to 730,46        //44
//Right menu bar ranges from 730,0 to 800,480

void scan_for_touch(void)
{
  uint32 offset;

  //Read the touch panel status
  tp_i2c_read_status();
  
  //Check if the panel is not touched
  if(havetouch == 0)
  {
    //Quit if so
    return;
  }
  
  //scope_test_TP();
  //xtouch_tmp=xtouch;
  //ytouch_tmp=ytouch;

  //Draw directly to screen
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
 
  //v1.01i1: a tap on the file name in the waveform viewer: its name (keyboard)
  if(scopesettings.waveviewmode && scope_file_tag_hit(xtouch, ytouch) && (viewcurrentindex < viewavailableitems))
  {
    tp_i2c_wait_for_touch_release();
    scope_name_edit(viewtype, viewfilenumberdata[viewcurrentindex]);
    return;
  }

  //Scan for where the touch is applied
  if((xtouch <= 730) && (ytouch <= 44))//46
  {
    //Top menu bar, so handle that
    //Check if in main menu button range
    if(xtouch <= 80)
    {
      //Check if in normal state
      if(!scopesettings.waveviewmode)
      {
        //Set the button active
        scope_menu_button(1);

        //Wait until touch is released
        tp_i2c_wait_for_touch_release();

        //Set the button inactive
        scope_menu_button(0);

        //Save the screen rectangle where the menu will be displayed
        display_set_destination_buffer(displaybuffer1);//2 0.026p zmenene
        display_copy_rect_from_screen(MAIN_MENU_XPOS, MAIN_MENU_YPOS, MAIN_MENU_WIDTH, MAIN_MENU_HEIGHT);//0  149 233

        //Go and setup the channel 1 menu
        scope_open_main_menu();

        //Go and handle the menu touch
        handle_main_menu_touch();

        //Restore the screen when done
        display_set_source_buffer(displaybuffer1);//2
        display_copy_rect_to_screen(MAIN_MENU_XPOS, MAIN_MENU_YPOS, MAIN_MENU_WIDTH, MAIN_MENU_HEIGHT);//0  149 233
        
        //set other values and clear view area
        if(scopesettings.long_mode) scope_preset_values();
            //scope_update_cursor_possition(); else scope_preset_values();
      }
      else
      {
        //Set the button active
        scope_main_return_button(1);

        //Wait until touch is released
        tp_i2c_wait_for_touch_release();

        //Switch back to the main menu button and set it inactive
        scope_menu_button(0);

        //Reset the wave view mode back to normal state
        scopesettings.waveviewmode = 0;
      }
    }
    //===========================================================================================================
    //Check if in maximum lignt button range
    else if((xtouch >= MAXLIGHT_BUTTON_XPOS) && (xtouch <= MAXLIGHT_BUTTON_XPOS+MAXLIGHT_BUTTON_WIDTH)) //535 545
    {
      //Set the button active
      scope_maxlight_item(2);
    
      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Toggle the max backlight brightness
      scopesettings.maxlight ^= 1;

      if(scopesettings.maxlight == 0)
      {
        //Set the icon to white sun
        scope_maxlight_item(0);
        //Set backlight brightness to user set value
        scope_set_maxlight(0);
      }
      else
      {  
        //Set the icon to yellow sun
        scope_maxlight_item(1);
        //Set backlight brightness to max
        scope_set_maxlight(1);
      }
    }
    //===========================================================================================================  
    //Check if in channel 1 settings button range
    else if((xtouch >= CH1_BUTTON_XPOS) && (xtouch <= CH1_BUTTON_XPOS + CH_BUTTON_BG_WIDTH))
    {
      //Set the button active
      scope_channel_settings(&scopesettings.channel1, 1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Set the button inactive
      scope_channel_settings(&scopesettings.channel1, 0);

      //Save the screen rectangle where the menu will be displayed
      display_set_destination_buffer(displaybuffer1);//2
      display_copy_rect_from_screen(CH1_MENU_XPOS, CH_MENU_YPOS, CH_MENU_WIDTH, CH_MENU_HEIGHT);

      //Go and setup the channel 1 menu
      scope_open_channel_menu(&scopesettings.channel1);
      
      //Signal the channel menu is opened
      channelmenuopen = 1;

      //Go and handle the menu touch
      handle_channel_menu_touch(&scopesettings.channel1);
      
      //Signal the channel menu is close
      //channelmenuopen = 0;

      //Restore the screen when done //netreba je v close_open_channel_menus
      //display_set_source_buffer(displaybuffer1);//2
      //display_copy_rect_to_screen(CH1_MENU_XPOS, CH_MENU_YPOS, CH_MENU_WIDTH, CH_MENU_HEIGHT);
    }
    //===========================================================================================================
    //Check if in channel 2 settings button range
    else if((xtouch >= CH2_BUTTON_XPOS) && (xtouch <= CH2_BUTTON_XPOS + CH_BUTTON_BG_WIDTH))
    {
      //Set the button active
      scope_channel_settings(&scopesettings.channel2, 1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Set the button inactive
      scope_channel_settings(&scopesettings.channel2, 0);

      //Save the screen rectangle where the menu will be displayed
      display_set_destination_buffer(displaybuffer1);
      display_copy_rect_from_screen(CH2_MENU_XPOS, CH_MENU_YPOS, CH_MENU_WIDTH, CH_MENU_HEIGHT);

      //Go and setup the channel 1 menu
      scope_open_channel_menu(&scopesettings.channel2);
      
      //Signal the channel menu is opened
      channelmenuopen = 1;
      
      //Go and handle the menu touch
      handle_channel_menu_touch(&scopesettings.channel2);
      
      //Signal the channel menu is close
      //channelmenuopen = 0;

      //Restore the screen when done //netreba je v close_open_channel_menus
      //display_set_source_buffer(displaybuffer1);
      //display_copy_rect_to_screen(CH2_MENU_XPOS, CH_MENU_YPOS, CH_MENU_WIDTH, CH_MENU_HEIGHT);
    }
    //===========================================================================================================
    //v1.00y3: ACQ, Move and T do nothing in the frequency response view (the sweep sets the rate and the trigger)
    else if(bode_is_active() && !scopesettings.waveviewmode && (xtouch >= ACQ_BUTTON_XPOS) && (xtouch <= TRIGGER_BUTTON_XPOS + TRIGGER_BUTTON_BG_WIDTH))
    {
      tp_i2c_wait_for_touch_release();
    }
    //Check if in acquisition button range & set short time base (long_mode = 0)
    else if(((xtouch >= ACQ_BUTTON_XPOS) && (xtouch <= ACQ_BUTTON_XPOS + ACQ_BUTTON_BG_WIDTH)))// && (!long_mode) )
    {
      //Set the button active
      scope_acqusition_settings(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Set the button inactive
      scope_acqusition_settings(0);

      //Save the screen rectangle where the menu will be displayed
      display_set_destination_buffer(displaybuffer1);
      display_copy_rect_from_screen(ACQ_MENU_XPOS, ACQ_MENU_YPOS, ACQ_MENU_WIDTH, ACQ_MENU_HEIGHT);

      //Go and setup the channel 1 menu
      scope_open_acquisition_menu();

      //Go and handle the menu touch
      handle_acquisition_menu_touch();

      //Restore the screen when done
      display_set_source_buffer(displaybuffer1);
      display_copy_rect_to_screen(ACQ_MENU_XPOS, ACQ_MENU_YPOS, ACQ_MENU_WIDTH, ACQ_MENU_HEIGHT);
    }
    //===========================================================================================================
    //v1.00y5: Move does nothing in the spectrum view (its cursors and settings do not use the move speed)
    else if(spectrum_is_active() && !scopesettings.waveviewmode && (xtouch >= MOVE_FAST_BUTTON_XPOS) && (xtouch <= MOVE_FAST_BUTTON_XPOS+MOVE_FAST_BUTTON_WIDTH))
    {
      tp_i2c_wait_for_touch_release();
    }
    //Check if in move speed button range
    else if((xtouch >= MOVE_FAST_BUTTON_XPOS) && (xtouch <= MOVE_FAST_BUTTON_XPOS+MOVE_FAST_BUTTON_WIDTH))//487 527
    {
      //Set the button active
      scope_move_speed(1);
      
      //if (dev_mode) watchdog_reset_now();


      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Toggle the speed
      scopesettings.movespeed ^= 1;

      //Set the button inactive and show the new state
      scope_move_speed(0);
    }  
    //===========================================================================================================
    //Check if in trigger settings button range
    else if((xtouch >= TRIGGER_BUTTON_XPOS) && (xtouch <= TRIGGER_BUTTON_XPOS+TRIGGER_BUTTON_BG_WIDTH))    
    {
      //Set the button active
      scope_trigger_settings(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Set the button inactive
      scope_trigger_settings(0);

      //Save the screen rectangle where the menu will be displayed
      display_set_destination_buffer(displaybuffer1);
      //display_copy_rect_from_screen(560, 46, 172, 246);//186
      display_copy_rect_from_screen(TRIGGER_MENU_XPOS, TRIGGER_MENU_YPOS, TRIGGER_MENU_WIDTH, TRIGGER_MENU_HEIGHT);

      //Go and setup the trigger menu
      scope_open_trigger_menu();
      
      //Signal the trigger menu is opened
      triggermenuopen = 1;

      //Go and handle the menu touch
      handle_trigger_menu_touch();
      
      //****************
      //Go and setup the channel 1 menu
      //scope_open_channel_menu(&scopesettings.channel1);
      
      //Signal the channel menu is opened
     // channelmenuopen = 1;

      //Go and handle the menu touch
      //handle_channel_menu_touch(&scopesettings.channel1);

      //***************

      //Restore the screen when done
      //display_set_source_buffer(displaybuffer1);
      //display_copy_rect_to_screen(560, 46, 172, 246);//186
      //display_copy_rect_to_screen(TRIGGER_MENU_XPOS, TRIGGER_MENU_YPOS, TRIGGER_MENU_WIDTH, TRIGGER_MENU_HEIGHT);
      
      //Preset screen and values to long time mod
      if(scopesettings.long_mode) scope_preset_values();  
    }
    //===========================================================================================================
    //******************
    //Check if in generator settings button range
    else if((xtouch >= GEN_BUTTON_XPOS) && (xtouch <= GEN_BUTTON_XPOS+GEN_BUTTON_BG_WIDTH))    
    {
      //Set the button active
      scope_generator_settings(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Set the button inactive
      scope_generator_settings(0);

      //Save the screen rectangle where the menu will be displayed
      display_set_destination_buffer(displaybuffer1);
      //display_copy_rect_from_screen(560, 46, 172, 246);//186
      display_copy_rect_from_screen(GEN_MENU_XPOS, GEN_MENU_YPOS, GEN_MENU_WIDTH, GEN_MENU_HEIGHT);

      //Go and setup the generator menu
      scope_open_generator_menu();
      
      //Signal the generator menu is opened
      genmenuopen = 1;

      //Go and handle the menu touch
      handle_generator_menu_touch();

      //Restore the screen when done
      //display_set_source_buffer(displaybuffer1);
      //display_copy_rect_to_screen(560, 46, 172, 246);//186
      //display_copy_rect_to_screen(GEN_MENU_XPOS, GEN_MENU_YPOS, GEN_MENU_WIDTH, GEN_MENU_HEIGHT);
      
      //Preset screen and values to long time mod
      if(scopesettings.long_mode) scope_preset_values();  
    }
    //******************
    //===========================================================================================================
  }
  else if(xtouch > 730)
  {
    //Check if control button is touched
#if 0 //v1.01f3: CTRL 46 high (5..50)
    if((ytouch >= 3) && (ytouch <= 57))
#endif
    if((ytouch >= 3) && (ytouch <= CTRL_HIT_BOTTOM))     //v1.01f3: 3..54
    {
      //Highlight the button if touched
      scope_control_button(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Button back to inactive state
      scope_control_button(0);

      //Toggle the right menu state
      //scopesettings.rightmenustate ^= 1;
      
#if 0 //v1.01f3: manual DC shift calibration removed (per-range steps of the base calibration)
      if ((dc_shift_cal)&&(scopesettings.rightmenustate < 2))
      {   scopesettings.rightmenustate = 2; 
      
          //frst run,reset
          if ((scopesettings.channel1.dc_shift_center<1)||(scopesettings.channel1.dc_shift_center>250))
          {
            scopesettings.channel1.dc_shift_center = 174;
            scopesettings.channel1.dc_shift_size   = 220;
            scopesettings.channel1.dc_shift_value  = 385;
    
            scopesettings.channel2.dc_shift_center = 174;
            scopesettings.channel2.dc_shift_size   = 220;
            scopesettings.channel2.dc_shift_value  = 385;
          }
      
      }    
      //else {if (scopesettings.rightmenustate < 2) scopesettings.rightmenustate ^= 1; 
      //          else scopesettings.rightmenustate = 0;}
      //v1.01b2: main -> V/div -> decoder page -> main (the decoder page not in the spectrum / Bode views)
      else
#endif
      //v1.01f3: only main <-> V/div (a state 2..4 left from an old wave file goes back to main)
      {
        if(scopesettings.rightmenustate == 0)
          scopesettings.rightmenustate = 1;
        //v1.01b3: no decoder page any more, its buttons are on the V/div page (main -> V/div -> main)
        //else if((scopesettings.rightmenustate == 1) && !spectrum_is_active() && !bode_is_active())
        //  scopesettings.rightmenustate = RIGHT_MENU_DECODER;
        else
          scopesettings.rightmenustate = 0;
      }
      
      //if dcshift menu and pres ctrl switch to normal scope menu
      //if (scopesettings.rightmenustate > 1) scopesettings.rightmenustate = 0;
      
      
      //if (scopesettings.rightmenustate > 0) scopesettings.rightmenustate = 0;
        //else scopesettings.rightmenustate = 1;

      //Display the changed state
      scope_setup_right_control_menu();
    }
    //Not then handle the menus based on the selected menu state
    else
    {
      //Right menu bar, so handle it according to the menu state
      if(scopesettings.rightmenustate == 0)
      {
        //Basic control state
        handle_right_basic_menu_touch();
      }
#if 0 //v1.01f3: state 5 is not set since v1.01b3
      //v1.01b2: the decoder page: Decoder opens its window, List the list
      else if(scopesettings.rightmenustate == RIGHT_MENU_DECODER)
      {
        if((ytouch >= 61) && (ytouch <= 115))
        {
          scope_right_decoder_button(1);
          scope_i2c_settings_window();
          scope_right_decoder_button(0);
        }
        else if((ytouch >= 119) && (ytouch <= 173))
        {
          scope_right_list_button(1);
          scope_i2c_list();
          scope_right_list_button(0);
        }
        else
          tp_i2c_wait_for_touch_release();
      }
#endif
      else
      {
        //Volts per div adjust state
        handle_right_volts_div_menu_touch();
      }
    }
  }
  else
  {
    //Main screen part, so handle that

    //v1.00q6: in the spectrum analyser view the trace area has the view's own buttons
    if(spectrum_is_active() && !scopesettings.waveviewmode)
    {
      spectrum_handle_touch();
      return;
    }

    //v1.00t1: and in the frequency response view
    if(bode_is_active() && !scopesettings.waveviewmode)
    {
      bode_handle_touch();
      return;
    }

    //v1.00s2: the record scroll box under the grid (as the MCP record slider): dragging moves the shown window over the
    //record (to the right = later samples), a touch outside the window first centres it there
    //v1.00z0: a logger roll record (after STOP or a saved one) scrolls in the same box
    if(scopesettings.long_mode && (ytouch >= 450) && (xtouch >= 2) && (xtouch <= 727) && scope_roll_slider_touch())
      return;

    if(!scopesettings.long_mode && (ytouch >= 450) && (xtouch >= 2) && (xtouch <= 727))
    {
      handle_record_slider_touch();
      return;
    }

    //Get timer ticks to detect touch duration
    previoustimerticks = timer0_get_ticks();

    //Set first touch position for movement detection
    previousxtouch = xtouch;
    previousytouch = ytouch;

    //Wait for touch to end and detect movement within the trace display section
    while(havetouch)
    {
      //Scan the touch panel for touch
      tp_i2c_read_status();

      //Check if there still is touch
      if(havetouch)
      {
        //Calculate the absolute x displacement
        if(xtouch < previousxtouch)
        {
          xtouchdisplacement = previousxtouch - xtouch;
        }
        else
        {
          xtouchdisplacement = xtouch - previousxtouch;
        }

        //Calculate the absolute y displacement
        if(ytouch < previousytouch)
        {
          ytouchdisplacement = previousytouch - ytouch;
        }
        else
        {
          ytouchdisplacement = ytouch - previousytouch;
        }

        //Check which of the two is the biggest
        if(xtouchdisplacement > ytouchdisplacement)
        {
          //Use the x displacement
          maxdisplacement = xtouchdisplacement;
        }
        else
        {
          //Use the y displacement
          maxdisplacement = ytouchdisplacement;
        }

        //Check if moved more than 2 pixels
        if(maxdisplacement > 2)
        {
          //Signal a movement of touch
          touchstate = TOUCH_STATE_HAVE_DISPLACEMENT;

          //Go and handle it
          break;
        }
      }
    }

    //Check if no big displacement detected. If there was, touchstate will not be zero
    if(touchstate == 0)
    {
      //See if it was short touch for time base change. Needs to be less then 200mS for that
      if((timer0_get_ticks() - previoustimerticks) < 200)
      {
        //Change the time base setting
        //scope_adjust_timebase();
        //v1.01a2: a tap on the I2C labels opens the list of transactions instead
        if(!scope_i2c_tap(xtouch, ytouch))
          scope_adjust_timebase_and_voltdiv();
      }

      //Done for now.
      return;
    }

    //Check if there is displacement that needs to be processed for trace and cursor movement
    if(touchstate)
    {
      //scope_test_TP();
      //Check if display in normal mode
      if(scopesettings.xymodedisplay == 0)
      {
        //Calculate absolute distances for the active traces and cursors
        
        //-----Check on x higher 60 & below 660 to decide early on which trace to move
        //Check on x higher 0 & below 660 to decide early on which trace to move
        //if(((xtouch > 60)&&(xtouch < 310))||((xtouch > 410)&&(xtouch < 660)))
       // if (((scopesettings.voltcursorsenable == 1) && ((xtouch > 60 && xtouch < 310) || (xtouch > 410 && xtouch < 660))) ||
        //      (scopesettings.voltcursorsenable == 0 && (xtouch > 0 && xtouch < 660))) 
              //(scopesettings.voltcursorsenable == 0 && (xtouch > 60 && xtouch < 660))) 
      if (((scopesettings.voltcursorsenable == 1) && ((xtouch > 60 && xtouch < 310) || (xtouch > 410 && xtouch < 660))) ||
              (scopesettings.voltcursorsenable == 0 && (xtouch > 60 && xtouch < 660))) 
          //(scopesettings.ref1)
        {
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.channel1.traceposition;

          //Check if touch point below the trace
          if(ytouch < offset)
          {
            //If so take the touch point of the offset for the distance
            distance_channel_1 = offset - ytouch;
          }
          else
          {
            //Otherwise take the offset of the touch point for the distance
            distance_channel_1 =  ytouch - offset;
          }
        
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.channel2.traceposition;

          //Check if touch point below the trace
          if(ytouch < offset)
          {
            //If so take the touch point of the offset for the distance
            distance_channel_2 = offset - ytouch;
          }
          else
          {
            //Otherwise take the offset of the touch point for the distance
            distance_channel_2 =  ytouch - offset;
          }
        
          //Check if touch closer to channel 1 center then channel 2 center
          if((distance_channel_1 < 30) && (distance_channel_1 < distance_channel_2) && (scopesettings.channel1.enable))
          {
            //Signal channel 1 trace is being moved and that the trigger point position can also be moved
            touchstate = TOUCH_STATE_MOVE_CHANNEL_1 | TOUCH_STATE_MOVE_TRIGGER_POINT;

            //v1.01i4: Move left / right only by the bar below: the trace moves up / down only
            if(hmove_bar_only)
              touchstate = TOUCH_STATE_MOVE_CHANNEL_1;

            //Go and handle it
            return;
          }
          //Not close to channel 1 or closer to channel 2 so check if close to channel 2
          else if((distance_channel_2 < 30) && (scopesettings.channel2.enable))
          {
            //Signal channel 2 trace is being moved and that the trigger point position can also be moved
            touchstate = TOUCH_STATE_MOVE_CHANNEL_2 | TOUCH_STATE_MOVE_TRIGGER_POINT; 

            //v1.01i4: Move left / right only by the bar below: the trace moves up / down only
            if(hmove_bar_only)
              touchstate = TOUCH_STATE_MOVE_CHANNEL_2;
                //else touchstate = TOUCH_STATE_MOVE_CHANNEL_1 | TOUCH_STATE_MOVE_TRIGGER_POINT;

            //Go and handle it
            return;
          }
        }
        //--------------------------------
        //Check on x below 60 to decide early on which trace to move
        if(xtouch < 60)
        {
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.ch_ref1.traceposition;
          //Check if touch point below the trace
          if(ytouch < offset)
          { //If so take the touch point of the offset for the distance
            distance_ch_ref_1 = offset - ytouch;
          }else
          {  //Otherwise take the offset of the touch point for the distance
            distance_ch_ref_1 =  ytouch - offset;
          } 
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.ch_ref2.traceposition;
          //Check if touch point below the trace
          if(ytouch < offset)
          { //If so take the touch point of the offset for the distance
            distance_ch_ref_2 = offset - ytouch;
          }else
          {  //Otherwise take the offset of the touch point for the distance
            distance_ch_ref_2 =  ytouch - offset;
          }
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.ch_ref3.traceposition;
          //Check if touch point below the trace
          if(ytouch < offset)
          { //If so take the touch point of the offset for the distance
            distance_ch_ref_3 = offset - ytouch;
          }else
          {  //Otherwise take the offset of the touch point for the distance
            distance_ch_ref_3 =  ytouch - offset;
          }
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.ch_ref4.traceposition;
          //Check if touch point below the trace
          if(ytouch < offset)
          { //If so take the touch point of the offset for the distance
            distance_ch_ref_4 = offset - ytouch;
          }else
          {  //Otherwise take the offset of the touch point for the distance
            distance_ch_ref_4 =  ytouch - offset;
          }
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.ch_ref5.traceposition;
          //Check if touch point below the trace
          if(ytouch < offset)
          { //If so take the touch point of the offset for the distance
            distance_ch_ref_5 = offset - ytouch;
          }else
          {  //Otherwise take the offset of the touch point for the distance
            distance_ch_ref_5 =  ytouch - offset;
          }
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.ch_ref6.traceposition;
          //Check if touch point below the trace
          if(ytouch < offset)
          { //If so take the touch point of the offset for the distance
            distance_ch_ref_6 = offset - ytouch;
          }else
          {  //Otherwise take the offset of the touch point for the distance
            distance_ch_ref_6 =  ytouch - offset;
          }
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.ch_ref7.traceposition;
          //Check if touch point below the trace
          if(ytouch < offset)
          { //If so take the touch point of the offset for the distance
          distance_ch_ref_7 = offset - ytouch;
          }else
          {  //Otherwise take the offset of the touch point for the distance
          distance_ch_ref_7 =  ytouch - offset;
          }
          //Need to make the trace offset in the same orientation as the touch
          offset = 449 - scopesettings.ch_ref8.traceposition;
          //Check if touch point below the trace
          if(ytouch < offset)
          { //If so take the touch point of the offset for the distance
            distance_ch_ref_8 = offset - ytouch;
          }else
          {  //Otherwise take the offset of the touch point for the distance
            distance_ch_ref_8 =  ytouch - offset;
          }

               if((distance_ch_ref_1 < 30)&&(scopesettings.ref1)) { touchstate = TOUCH_STATE_MOVE_REF1; return; }
          else if((distance_ch_ref_2 < 30)&&(scopesettings.ref2)) { touchstate = TOUCH_STATE_MOVE_REF2; return; }
          else if((distance_ch_ref_3 < 30)&&(scopesettings.ref3)) { touchstate = TOUCH_STATE_MOVE_REF3; return; }
          else if((distance_ch_ref_4 < 30)&&(scopesettings.ref4)) { touchstate = TOUCH_STATE_MOVE_REF4; return; }
          else if((distance_ch_ref_5 < 30)&&(scopesettings.ref5)) { touchstate = TOUCH_STATE_MOVE_REF5; return; }
          else if((distance_ch_ref_6 < 30)&&(scopesettings.ref6)) { touchstate = TOUCH_STATE_MOVE_REF6; return; }
          else if((distance_ch_ref_7 < 30)&&(scopesettings.ref7)) { touchstate = TOUCH_STATE_MOVE_REF7; return; }
          else if((distance_ch_ref_8 < 30)&&(scopesettings.ref8)) { touchstate = TOUCH_STATE_MOVE_REF8; return; }
        }

        //This bit needs to be skipped for time base 200mS/div - 20mS/div
        //Hardware trigger seems to be available only from 10mS/div - 10nS/div

        //Check on x above 660 to decide early on move of trigger level offset
        //v1.00z8: not with the EXT trigger (fixed logic level, its pointer can not be moved)
        if((xtouch > 660) && !scope_ext_trigger_active())
        {
          //Need to make the trigger level offset in the same orientation as the touch
          offset = 448 - scopesettings.triggerverticalposition;

          //Check if touch point below the trace
          if(ytouch < offset)
          {
            //If so take the touch point of the offset for the distance
            distance_trigger_level = offset - ytouch;
          }
          else
          {
            //Otherwise take the offset of the touch point for the distance
            distance_trigger_level =  ytouch - offset;
          }

          //Check if close to trigger level pointer
          if(distance_trigger_level < 30)
          {
            //Signal trigger level is being moved
            touchstate = TOUCH_STATE_MOVE_TRIGGER_LEVEL;

            //Go and handle it
            return;
          }
        }

        //Check if time cursor is enabled
        if(scopesettings.timecursorsenable)
        {
          //Check if touch point left of the left cursor
          if(xtouch < scopesettings.timecursor1position)
          {
            //If so take the touch point of the offset for the distance
            distance_time_cursor_left = scopesettings.timecursor1position - xtouch;
            //for lock move cursor
            if(scopesettings.lockcursors) distance_time_cursor_right = scopesettings.timecursor2position - xtouch;
          }
          else
          {
            //Otherwise take the offset of the touch point for the distance
            distance_time_cursor_left =  xtouch - scopesettings.timecursor1position;
            //for lock move cursor
            if(scopesettings.lockcursors) distance_time_cursor_right =  xtouch - scopesettings.timecursor2position;
          }

          //Check if touch point left of the right cursor
          if(xtouch < scopesettings.timecursor2position)
          {
            //If so take the touch point of the offset for the distance
            distance_time_cursor_right = scopesettings.timecursor2position - xtouch;
          }
          else
          {
            //Otherwise take the offset of the touch point for the distance
            distance_time_cursor_right =  xtouch - scopesettings.timecursor2position;
          }

          //Check if touch closer to left cursor then right cursor
          if((distance_time_cursor_left < 30) && (distance_time_cursor_left < distance_time_cursor_right))
          {
            //Signal left time cursor is being moved
            touchstate = TOUCH_STATE_MOVE_TIME_CURSOR_LEFT;
            
            //Go and handle it
            return;
          }
          //Not close to left cursor or closer to right cursor so check if close to right cursor
          else if(distance_time_cursor_right < 30)
          {
            //Signal right time cursor is being moved
            touchstate = TOUCH_STATE_MOVE_TIME_CURSOR_RIGHT;
            
            //Go and handle it
            return;
          }
        }

        //Check if volt cursor is enabled
        if((scopesettings.voltcursorsenable)&&(xtouch > 60))
        {
          //Check if touch point under of the bottom cursor
          //if(previousytouch < scopesettings.voltcursor2position)
          if(ytouch < scopesettings.voltcursor2position)
          {
            //If so take the touch point of the offset for the distance
            distance_volt_cursor_bottom = scopesettings.voltcursor2position - ytouch;
            //for lock move cursor
            if(scopesettings.lockcursors) distance_volt_cursor_top = scopesettings.voltcursor1position - ytouch;
          }
          else
          {
            //Otherwise take the offset of the touch point for the distance
            distance_volt_cursor_bottom =  ytouch - scopesettings.voltcursor2position;
            //for lock move cursor
            if(scopesettings.lockcursors) distance_volt_cursor_top =  ytouch - scopesettings.voltcursor1position;
          }
          
          //Check if touch point under of the top cursor
          if(ytouch < scopesettings.voltcursor1position)
          {
            //If so take the touch point of the offset for the distance
            distance_volt_cursor_top = scopesettings.voltcursor1position - ytouch;
            //for lock move cursor
            //if(scopesettings.lockcursors) distance_volt_cursor_bottom = scopesettings.voltcursor2position - ytouch;
          }
          else
          {
            //Otherwise take the offset of the touch point for the distance
            distance_volt_cursor_top =  ytouch - scopesettings.voltcursor1position;
            //for lock move cursor
            //if(scopesettings.lockcursors) distance_volt_cursor_bottom =  ytouch - scopesettings.voltcursor2position;
          }

          //Check if touch closer to top cursor then bottom cursor
          if((distance_volt_cursor_top < 30) && (distance_volt_cursor_top < distance_volt_cursor_bottom))
          {
            //Signal top volt cursor is being moved
            touchstate = TOUCH_STATE_MOVE_VOLT_CURSOR_TOP;

            //Go and handle it
            return;
          }
          //Not close to top cursor or closer to bottom cursor so check if close to bottom cursor
          else if(distance_volt_cursor_bottom < 30)//30
          {
            //Signal bottom volt cursor is being moved
            touchstate = TOUCH_STATE_MOVE_VOLT_CURSOR_BOTTOM;

            //Go and handle it
            return;
          }
        }

        //Down to here for the skip

        //No other object selected so far then check again on the signal traces
        //When channel 1 or channel2 or only x movement signal that the trigger point can also be moved.
        touchstate = TOUCH_STATE_MOVE_TRIGGER_POINT;

        //v1.01i4: Move left / right only by the bar below: only a drag started in the strip of the H pointer (top of the
        //grid) moves the trigger point
        if(hmove_bar_only && (previousytouch > 74))
        {
          //The drag ends here (no tap action when the finger comes up)
          tp_i2c_wait_for_touch_release();
          touchstate = TOUCH_STATE_INACTIVE;
        }
        /*
        //Check if touch closer to channel 1 center then channel 2 center
        if((distance_channel_1 < 30) && (distance_channel_1 < distance_channel_2))
        {
          //Signal channel 1 trace is being moved
          touchstate |= TOUCH_STATE_MOVE_CHANNEL_1;
        }
        //Not close to channel 1 or closer to channel 2 so check if close to channel 2
        else if(distance_channel_2 < 30)
        {
          //Signal channel 2 trace is being moved
          touchstate |= TOUCH_STATE_MOVE_CHANNEL_2;
        }
        */
      }
      else
      {
        //Display in x-y mode, so signal this in touchstate
        touchstate = TOUCH_STATE_X_Y_MODE;
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//**********************************************************************************************************************************
//----------------------------------------------------------------------------------------------------------------------------------

//v1.01f3: a copy of the whole screen for a full screen page to put back at its Close. With the main menu open over the
//screen (under_main_menu) its area in the copy is taken from displaybuffer1 (the screen under the menu), so the page
//closes straight to the final screen and not first to the screen with the menu on it.
static uint8 settings_from_main_menu = 0;

static void page_save_screen(uint16 *buf, int under_main_menu)
{
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_destination_buffer(buf);
  display_copy_rect_from_screen(0, 0, 800, 480);

  if(under_main_menu)
  {
    display_set_screen_buffer(buf);
    display_set_source_buffer(displaybuffer1);
    display_copy_rect_to_screen(MAIN_MENU_XPOS, MAIN_MENU_YPOS, MAIN_MENU_WIDTH, MAIN_MENU_HEIGHT);
    display_set_screen_buffer((uint16 *)maindisplaybuffer);
  }
}

void handle_main_menu_touch(void)
{
  uint8 tmp;                            //for set boot mode
  
  //Stay in the menu as long as there is no touch outside the menu
  while(1)
  {
    //Scan the touch panel for touch
    tp_i2c_read_status();

    //Check if there is touch
    if(havetouch)
    {
      //Check if touch within the menu field
      if((xtouch >= MAIN_MENU_XPOS) && (xtouch <= MAIN_MENU_XPOS + MAIN_MENU_WIDTH) && (ytouch >= MAIN_MENU_YPOS) && (ytouch <= MAIN_MENU_YPOS + MAIN_MENU_HEIGHT))
      {
        //v1.00q5: eight rows of MM_PITCH as in the MCP firmware (the old y ranges are kept as comments)
        int mm_row = (ytouch - MAIN_MENU_YPOS) / MM_PITCH;

        if(mm_row >= MM_ROWS)
          mm_row = MM_ROWS - 1;

        //Check if on scope: close the menu and return to the scope
        if(mm_row == MM_ROW_SCOPE)
        {
          //Close any other open menu
          close_open_menus(1);

          //Set the button active
          scope_main_menu_item(MM_ROW_SCOPE, 1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          //v1.00q6: leave the spectrum analyser view
          spectrum_set_active(0);

          //v1.00t1: and the frequency response view
          bode_set_active(0);

          //v1.00r8: the cursor buttons show T / V again
          scope_setup_right_control_menu();

          //Need to exit the loop here, the caller restores the screen under the menu
          return;
        }
        //Check if on spectrum analyser (v1.00q6): close the menu and switch the view on
        else if((mm_row == MM_ROW_SPECTRUM) && MM_SPECTRUM_AVAILABLE)
        {
          //Close any other open menu
          close_open_menus(1);

          //Set the button active
          scope_main_menu_item(MM_ROW_SPECTRUM, 1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          //Switch the spectrum analyser view on, it is drawn with the next trace display
          bode_set_active(0);
          spectrum_set_active(1);

          //v1.00r8: the cursor buttons show F / L in this view
          scope_setup_right_control_menu();

          //Need to exit the loop here, the caller restores the screen under the menu
          return;
        }
        //v1.00t1: frequency response: close the menu and switch the view on (the spectrum view off)
        else if((mm_row == MM_ROW_BODE) && MM_BODE_AVAILABLE)
        {
          //Close any other open menu
          close_open_menus(1);

          //Set the button active
          scope_main_menu_item(MM_ROW_BODE, 1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          spectrum_set_active(0);
          bode_set_active(1);

          scope_setup_right_control_menu();

          //Need to exit the loop here, the caller restores the screen under the menu
          return;
        }
        //v1.01i9: Logic analyzer: its own full screen page (as Diagnostics), the scope screen back at Close
        else if(mm_row == MM_ROW_LA)
        {
          close_open_menus(1);

          scope_main_menu_item(MM_ROW_LA, 1);

          tp_i2c_wait_for_touch_release();

          page_save_screen(displaybuffer2, 1);

          la_page();

          display_set_source_buffer(displaybuffer2);
          display_set_screen_buffer((uint16 *)maindisplaybuffer);
          display_copy_rect_to_screen(0, 0, 800, 480);

          return;
        }
        //Check if on a row that is not available: nothing happens
        else if((mm_row == MM_ROW_SPECTRUM) || (mm_row == MM_ROW_BODE))
        {
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
        }
        //Check if on system settings
        //if((ytouch >= 46) && (ytouch <= 105))
        else if(mm_row == MM_ROW_SETTINGS)
        {
          //v1.00s7: Settings opens the full screen settings page with all settings (the system settings side menu and
          //its fold-outs are no longer used)
          //Close any other open menu
          close_open_menus(1);

          //Set the button active
          scope_main_menu_system_settings(1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          //The page until Close; it puts the screen back as it was
          //v1.01f3: without the main menu (its area from displaybuffer1 in the saved copy): no menu flash at Close
          settings_from_main_menu = 1;
          handle_settings_page();
          settings_from_main_menu = 0;

          //Need to exit the loop here, the caller restores the screen under the main menu
          return;
        }
        //Check if on picture view
        //else if((ytouch >= 107) && (ytouch <= 164))
        else if(mm_row == MM_ROW_PICTURES)
        {
          //Close any other open menu
          close_open_menus(1);

          //Set the button active
          scope_main_menu_picture_view(1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          //Signal viewing of pictures
          //v1.00v5: the pictures of the active view
          viewtype = scope_picture_view_type();

          //Switch to picture view screen and stay there until return is pressed
          scope_setup_view_screen();

          //Need to exit the loop here
          return;
        }
        //Check if on waveform view
        //else if((ytouch >= 166) && (ytouch <= 223))//+57
        else if(mm_row == MM_ROW_WAVEFORMS)
        {
          //Close any other open menu
          close_open_menus(1);

          //Set the button active
          scope_main_menu_waveform_view(1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          //Signal viewing of pictures
          //v1.00v3: in the frequency response / spectrum view the saved files of that view
          viewtype = bode_is_active() ? VIEW_TYPE_BODE : spectrum_is_active() ? VIEW_TYPE_SPECTRUM : VIEW_TYPE_WAVEFORM;

          //Switch to waveform view screen and stay there until return is pressed
          scope_setup_view_screen();

          //Need to exit the loop here
          return;
        }
        //Check if on diagnostic_screen
        //else if((ytouch >= 225) && (ytouch <= 282))//278
        else if(mm_row == MM_ROW_DIAGNOSTICS)
        {
          //Close any other open menu
          close_open_menus(1);
            
          //Signal the system settings menu is closed
          //systemsettingsmenuopen = 0;
          
          //Set the button active
          scope_main_menu_diagnostic_view(1);
          //Set the button inactive
          //scope_main_menu_system_settings(0);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
 
#if 0 //v1.01f3: the screen under the menu put back only in the copy (no menu-less screen shown first), tabbed page
          //Restore the main screen before entering the diagnostic_screen
          display_set_source_buffer(displaybuffer1);//2 0.26p
          //display_copy_rect_to_screen(2, 46, 149, 292);//149 233
          display_copy_rect_to_screen(MAIN_MENU_XPOS, MAIN_MENU_YPOS, MAIN_MENU_WIDTH, MAIN_MENU_HEIGHT);//149 233

          //And make a copy of it to return to
          display_set_destination_buffer(displaybuffer2);
          display_copy_rect_from_screen(0, 0, 800, 480);

          //Show the scope diagnostic screen
          scope_open_diagnostic_view();
            
          handle_diagnostic_view_touch();
            
          //Copy back the original screen to continue were left of
          display_set_source_buffer(displaybuffer2);
          display_copy_rect_to_screen(0, 0, 800, 480);
#endif
          //v1.01f3: a copy of the screen to return to, with the area of the main menu as it is under the menu
          //(displaybuffer1), so Close shows the final screen at once; the page draws itself (handle_diagnostic_view_touch)
          page_save_screen(displaybuffer2, 1);

          handle_diagnostic_view_touch();

          //Copy back the original screen to continue were left of
          display_set_source_buffer(displaybuffer2);
          display_set_screen_buffer((uint16 *)maindisplaybuffer);
          display_copy_rect_to_screen(0, 0, 800, 480);
  
          //Need to exit the loop here
          return;  
          
        }
        //Check if on USB connection
        //else if((ytouch >= 284) && (ytouch <= 341))
        else if(mm_row == MM_ROW_USB)
        {
          //Close any other open menu
          close_open_menus(1);

          //Set the button active
          scope_main_menu_usb_connection(1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          //Restore the main screen before entering the USB screen
          display_set_source_buffer(displaybuffer1);//2 0.026p
          //display_copy_rect_to_screen(2, 46, 149, 292);//149 233
          display_copy_rect_to_screen(MAIN_MENU_XPOS, MAIN_MENU_YPOS, MAIN_MENU_WIDTH, MAIN_MENU_HEIGHT);//149 233


          //And make a copy of it to return to
          display_set_destination_buffer(displaybuffer2);
          display_copy_rect_from_screen(0, 0, 800, 480);

          //Show and handle the usb connection here
          scope_setup_usb_screen();

          //Copy back the original screen to continue were left of
          display_set_source_buffer(displaybuffer2);
          display_copy_rect_to_screen(0, 0, 800, 480);

          //Need to exit the loop here
          return;
        }
      }
      
      //**--------------------------------------------------------
      
      //Check on system settings menu opened and being touched
      //v1.00s4: five rows: Display (47..103), X-Y mode display (105..162), Baseline calibration (164..221), RTC settings
      //(223..280), Other settings (282..339)
      //else if(systemsettingsmenuopen && (xtouch >= 150) && (xtouch <= 394) && (ytouch >= 46) && (ytouch <= 470))//399 //458
      else if(systemsettingsmenuopen && (xtouch >= 150) && (xtouch <= 394) && (ytouch >= 46) && (ytouch <= (SYSTEM_MENU_YPOS + SYSTEM_MENU_HEIGHT)))
      {
        //Check if on Display (v1.00s4, was screen brightness): opens the Display panel with both brightness sliders
        if((ytouch >= 47) && (ytouch <= 103))
        {
          //Check if already open
          if(screenbrightnessopen == 0)
          {
            //Close any of the sub menus if open
            close_open_menus(0);

            //Set this item active
            scope_system_settings_screen_brightness_item(1);

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();

            //Show the Display panel
            //scope_open_slider(395, 46, scopesettings.screenbrightness);
            scope_open_display_panel();

            //Signal the Display panel is opened
            screenbrightnessopen = 1;
          }
        }
        //Check if on grid brightness (v1.00s4: in the Display panel now, this row is gone)
        else if(0)
        {
          //Check if already open
          if(gridbrightnessopen == 0)
          {
            //Close any of the sub menus if open
            close_open_menus(0);

            //Set this item active
            scope_system_settings_grid_brightness_item(1);

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();

            //Show the screen brightness slider
            scope_open_slider(395, 104, scopesettings.gridbrightness);

            //Signal the screen brightness slider is opened
            gridbrightnessopen = 1;
          }
        }
        //Check if on OTHER SETINGS (v1.00s4: row 4, was 164..221)
        else if((ytouch >= 282) && (ytouch <= 339))
        {
          //Close any of the sub menus if open
          //close_open_menus(0);

          //Wait until touch is released
          //tp_i2c_wait_for_touch_release();

          //v1.00s5: Other settings is a full screen page with tabs (handle_settings_page), it returns to this menu
          //Check if already open
          if(othersettingsopen == 0)
          {
            //Close any of the sub menus if open
            close_open_menus(0);
            
            //Set this item active
            scope_system_settings_other_settings_item(1);
 
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Save the screen under the menu
            //display_set_destination_buffer(displaybuffer3);
            //display_copy_rect_from_screen(OTHER_MENU_XPOS, OTHER_MENU_YPOS, OTHER_MENU_WIDTH, OTHER_MENU_HEIGHT);
            
            //Show the other settings menu
            //scope_system_settings_open_other_settings_menu();

            //Signal the menu other_settings is opened
            //othersettingsopen = 1;

            //The page until Close, then back to the system settings menu
            handle_settings_page();

            //Set this item inactive
            scope_system_settings_other_settings_item(0);
          }
        }
        //Check if on baseline calibration (v1.00s4: row 2, was 223..280)
        else if((ytouch >= 164) && (ytouch <= 221))
        {
          //Check if already open
          if(calibrationopen == 0)
          {
            //Close any of the sub menus if open
            close_open_menus(0);

            //Set this item active
            scope_system_settings_calibration_item(1);

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();

            //Show the start text
            scope_open_calibration_start_text();

            //Signal the calibration text is opened
            calibrationopen = 1;
          }
        }
        //Check if on x-y mode display (v1.00s4: row 1, was 282..339)
        else if((ytouch >= 105) && (ytouch <= 162))
        {
          //Close any of the sub menus if open
          close_open_menus(0);

          //Toggle the x-y mode display state
          scopesettings.xymodedisplay ^= 1;

          //Show the state
          scope_system_settings_x_y_mode_item(1);
          //scope_display_slide_button(326, 299, scopesettings.xymodedisplay, MAGENTA_COLOR);
         
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
        }
        //check on notification confirmation (v1.00s4: moved to Other settings, this row is gone)
        else if(0)
        {
          //Close any of the sub menus if open
          close_open_menus(0);

          //Toggle the notification confirmation mode
          scopesettings.confirmationmode ^= 1;

          //Show the state
          scope_system_settings_confirmation_item(1);
          //scope_display_slide_button(326, 358, scopesettings.confirmationmode, GREEN_COLOR);
          
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
        }
        //check on RTC settings (v1.00s4: row 3, was 405..470)
        else if((ytouch >= 223) && (ytouch <= 280))
        {
          //Check if already open
          if(RTCsettingsopen == 0)
          {
            //Close any of the sub menus if open
            close_open_menus(0);
            
            //Set this item active
            scope_system_settings_RTC_settings_item(1);

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Save the screen under the menu
            display_set_destination_buffer(displaybuffer3);
            display_copy_rect_from_screen(RTC_MENU_XPOS, RTC_MENU_YPOS, RTC_MENU_WIDTH, RTC_MENU_HEIGHT);
            
            //Show the RTC settings menu
            scope_open_RTC_settings_menu();

            //Signal the menu RTC_settings is opened
            RTCsettingsopen = 1;
          }
        }
      }
      //****----------------------------------------------------------------------      
            //****----------------------------------------------------------------------      
      //v1.00s4: grouped Other settings menu, the item from the y position (os_item_at)
      else if(othersettingsopen && (xtouch >= OTHER_MENU_XPOS) && (xtouch <= OTHER_MENU_XPOS + OTHER_MENU_WIDTH) && (ytouch >= OTHER_MENU_YPOS) && (ytouch <= OTHER_MENU_YPOS + OTHER_MENU_HEIGHT))
      {
        switch(os_item_at(ytouch))
        {
          case OS_BOOT:
            //Toggle the Boot_menu
            tmp = (boot_menu_start & 0x04)>>2;
            tmp ^= 1;
            boot_menu_start &= 0x03;
            boot_menu_start |= tmp<<2;
            scope_system_settings_other_settings_boot_menu_item();
            break;

          case OS_DEFSTART:
            //Toggle the Default start
            tmp = (boot_menu_start & 0x03);
            if (tmp < 2) tmp++; else tmp = 0;
            boot_menu_start &= 0x04;
            boot_menu_start |= tmp;
            scope_system_settings_other_settings_default_start_item();
            break;

          case OS_REFSTART:
            scopesettings.ref_on_startup ^= 1;
            scope_system_settings_other_settings_ref_on_start_item();
            break;

          case OS_AUTOSETUP:
            scopesettings.new_autosetup ^= 1;
            scope_system_settings_other_settings_new_autosetup_item();
            break;

          case OS_LOCKCUR:
            scopesettings.lockcursors ^= 1;
            scope_system_settings_other_settings_lock_cursor_item();
            break;

          case OS_CONFIRM:
            scopesettings.confirmationmode ^= 1;
            scope_system_settings_other_settings_confirmation_item();
            break;

          case OS_BMPTAG:
            tag_in_BMP ^= 1;
            scope_system_settings_other_settings_BMP_mark_item();
            break;

          case OS_USBSERIAL:
            USB_CH340 ^= 1;
            usb_device_apply_mode();     //v1.01m3: at once
            scope_system_settings_other_settings_CH340_mode_item();
            break;

#if 0 //v1.01f3: manual DC shift calibration removed
          case OS_DCSHIFT:
            dc_shift_cal ^= 1;
            scope_system_settings_other_settings_dc_shift_cal_item();
            break;
#endif

          case OS_DEVMODE:
            dev_mode ^= 1;
            scope_system_settings_other_settings_dev_mode_item();
            break;

          default:
            break;
        }

        //Wait until touch is released
        tp_i2c_wait_for_touch_release();
      }
      //Original Other settings touch handling (up to v1.00s3)
#if 0
      else if(othersettingsopen && (xtouch >= OTHER_MENU_XPOS) && (xtouch <= OTHER_MENU_XPOS + OTHER_MENU_WIDTH) && (ytouch >= OTHER_MENU_YPOS) && (ytouch <= OTHER_MENU_YPOS + OTHER_MENU_HEIGHT+15))
      {
        //Check if touch button Boot menu
        if((ytouch >= OTHER_MENU_YPOS) && (ytouch <= OTHER_MENU_YPOS + 46))//+59
        {
          //Toggle the Boot_menu
          tmp = (boot_menu_start & 0x04)>>2;
          tmp ^= 1;
          boot_menu_start &= 0x03;
          boot_menu_start |= tmp<<2;
            
          //Set this item active
          scope_system_settings_other_settings_boot_menu_item();
          //scope_system_settings_other_settings_default_start_item(0);
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
        }
        //Check if touch default start
        else if((ytouch >= OTHER_MENU_YPOS + 46) && (ytouch <= OTHER_MENU_YPOS + 92))//59-118
        {    
          //Toggle the Default start
          tmp = (boot_menu_start & 0x03);
          if (tmp < 2) tmp++; else tmp = 0;  
          boot_menu_start &= 0x04;
          boot_menu_start |= tmp;
                  
          //Set this item active
          scope_system_settings_other_settings_default_start_item();
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
        } 
        //Check if touch button NEWAUTOSETUP 
        else if((ytouch >= OTHER_MENU_YPOS + 92) && (ytouch <= OTHER_MENU_YPOS + 138))//118-177
        {    
          //Toggle the new_autosetup
          scopesettings.new_autosetup ^= 1;
          
          //Set this item active
          scope_system_settings_other_settings_new_autosetup_item();
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
        }    
        //Check if touch button lock cursors
        else if((ytouch >= OTHER_MENU_YPOS + 138) && (ytouch <= OTHER_MENU_YPOS + 184))
        {
          //Toggle the lock cursors
          scopesettings.lockcursors ^= 1;
                  
          //Set this item active
          scope_system_settings_other_settings_lock_cursor_item();
          
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
        }
        //Check if touch button DC shift calibration
        else if((ytouch >= OTHER_MENU_YPOS + 184) && (ytouch <= OTHER_MENU_YPOS + 230))
        {    
          //Toggle the shift_cal
          dc_shift_cal ^= 1;
          
          //Set this item active
          scope_system_settings_other_settings_dc_shift_cal_item();
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
        }
        //Check if touch button USB CH340 mode
        else if((ytouch >= OTHER_MENU_YPOS + 230) && (ytouch <= OTHER_MENU_YPOS + 276))
        {    
          //Toggle the USB_CH340
          USB_CH340 ^= 1;
          
          //Set this item active
          scope_system_settings_other_settings_CH340_mode_item();
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
        }
        //Check if touch button developer mode
        else if((ytouch >= OTHER_MENU_YPOS + 276) && (ytouch <= OTHER_MENU_YPOS + 322))
        {    
          //Toggle the dev_mode
          dev_mode ^= 1;
          
          //Set this item active
          scope_system_settings_other_settings_dev_mode_item();
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
        }
        //Check if touch button Add a tag to BMP
        else if((ytouch >= OTHER_MENU_YPOS + 322) && (ytouch <= OTHER_MENU_YPOS + 368))
        {    
          //Toggle the tag_in_BMP
          tag_in_BMP ^= 1;
          
          //Set this item active
          scope_system_settings_other_settings_BMP_mark_item();
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
        }
        //Check if touch button ref_on_start 
        else if((ytouch >= OTHER_MENU_YPOS + 368) && (ytouch <= OTHER_MENU_YPOS + 425))//413
        {    
          //Toggle the ref_on_start
          scopesettings.ref_on_startup ^= 1;
          
          //Set this item active
          scope_system_settings_other_settings_ref_on_start_item();
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
        }
      }
#endif
        //------------------------------------------------------------------------------------------------
      else if(RTCsettingsopen && (xtouch >= 395) && (xtouch <= 595) && (ytouch >= 106) && (ytouch <= 470))
      {
        //Check if on RTC is pushed
        if((ytouch >= 405) && (ytouch <= 470))
        {
          //Toggle the ON/OFF RTC state
          onoffRTC ^= 1;
              
          if (onoffRTC)
          { //Read time for RTC
            get_fattime();    
            //Show the state
            scope_system_settings_hour_item_value(); 
            scope_system_settings_minute_item_value(); 
            scope_system_settings_day_item_value(); 
            scope_system_settings_month_item_value(); 
            scope_system_settings_year_item_value(); 
          } else       
              {//Clear TIME on display
                display_set_fg_color(BLACK_COLOR);
                //display_fill_rect(647, 5, 50, 13);
                display_fill_rect(TIME_TEXT_XPOS, TIME_TEXT_YPOS, TIME_TEXT_WIDTH, TIME_TEXT_HEIGHT);
              }

          //Show the state
          scope_display_slide_button(530, 419, onoffRTC, GREEN_COLOR); 
        }
        
        //Check if year (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 354) && (ytouch <= 378))
        {       
          //Decrement year and sent to RTC
          yearDown();

          //Show the state
          scope_system_settings_year_item_value(); 
        }
        
        //Check if year (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 354) && (ytouch <= 378))
        {
          //Increment year and sent to RTC
          yearUp();
                    
          //Show the state
          scope_system_settings_year_item_value();
        }
        
        //Check if month (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 295) && (ytouch <= 319))
        {
          //Decrement month and sent to RTC
          monthDown();

          //Show the state
          scope_system_settings_month_item_value(); 
        }
        
        //Check if month (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 295) && (ytouch <= 319))
        {
          //Increment month and sent to RTC
          monthUp();
                    
          //Show the state
          scope_system_settings_month_item_value();
        }
        //Check if day (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 237) && (ytouch <= 261))
        {
          //Decrement day and sent to RTC
          dayDown();

          //Show the state
          scope_system_settings_day_item_value(); 
        }
        
        //Check if day (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 237) && (ytouch <= 261))
        {
          //Increment day and sent to RTC
          dayUp();
                    
          //Show the state
          scope_system_settings_day_item_value();
        }
        
        //Check if minutes (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 178) && (ytouch <= 202))
        {
          //Decrement minutes and sent to RTC
          minuteDown();

          //Show the state
          scope_system_settings_minute_item_value(); 
        }
        
        //Check if minutes (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 178) && (ytouch <= 202))
        {
          //Increment minutes and sent to RTC
          minuteUp();
                    
          //Show the state
          scope_system_settings_minute_item_value();
        }
        
        //Check if hours (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 119) && (ytouch <= 143))
        {
          //Decrement hours and sent to RTC
          hourDown();

          //Show the state
          scope_system_settings_hour_item_value(); 
        }
        
        //Check if hours (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 119) && (ytouch <= 143))
        {
          //Increment hours and sent to RTC
          hourUp();
                    
          //Show the state
          scope_system_settings_hour_item_value();
        }
        
        //Wait until touch is released
        tp_i2c_wait_for_touch_release();
      }
        
       //*********************************************************************************************************
      //--------------------------------------------------------------------------------------------------------
      //Check on screen brightness slider opened and being touched
      //v1.00s4: the Display panel (screenbrightnessopen): screen brightness slider, grid brightness slider, transparent
      //measurements switch
      else if(screenbrightnessopen && (xtouch >= 395) && (xtouch <= 726) && (ytouch >= 46) && (ytouch <= 104))
      {
        //Move the slider to a new position and check if there was a change in position
        if(scope_move_slider(395, 46, &scopesettings.screenbrightness))
        {
          //Update the setting in the system settings menu
          scope_system_settings_screen_brightness_value();

          //Update the actual screen brightness
          fpga_set_translated_brightness();
        }
      }
      //Check on grid brightness slider opened and being touched
      else if(screenbrightnessopen && (xtouch >= 395) && (xtouch <= 726) && (ytouch >= 105) && (ytouch <= 161))
      {
        //Move the slider to a new position and check if there was a change in position
        if(scope_move_slider(395, 104, &scopesettings.gridbrightness))
        {
          //Update the setting in the system settings menu
          scope_system_settings_grid_brightness_value();

          //Update the actual grid brightness if needed. There is no direct update of the background!
        }
      }
      //v1.00s5: the transparent measurements switch moved from the Display panel to MEASURES / Other settings
      //Check on calibration start text opened and being touched
      else if((calibrationopen == 1) && (xtouch >= 395) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
      {
        //Check if touch is on the button
        if((xtouch >= 517) && (xtouch <= 583) && (ytouch >= 230) && (ytouch <= 272))
        {
          //Highlight the button
          scope_display_ok_button(517, 230, 1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          //Show the baseline calibration active text
          scope_show_calibrating_text();
          ///*
          //Start the calibration process
          if(scope_do_baseline_calibration() == 0)//docasne vypnute
            {
            //if (dev_mode) display_decimal(500, 400, failflag);
            //Show the Offset calibration FAILED text
            scope_show_calibration_fail();
            //Cancel Input calibration
            calibrationfail = 0;
            timer0_delay(1500);
            } 
            else
          //*/  //Show the calibration successful text if all went well
            scope_show_calibration_done_text();   

          //Signal calibration has been done
          calibrationopen = 2;
                    
          //Close menu if confirmation mode is inactive & calibration is OK, delay 700ms
          if((!scopesettings.confirmationmode)&&(!calibrationfail)) {timer0_delay(700);close_open_menus(1);return;}
          
          timer0_delay(1000);   //700
          //Show the Input calibration text 
          if (calibrationfail) scope_show_Input_calibration();  
        }   
      }
      //-********************************************************************************************************
      //Check on Input_calibration text opened and OK touched
      else if((calibrationfail) && (calibrationopen == 2) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
      {
          //Highlight the button
          scope_display_ok_button(517, 230, 1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
            
          //Show the calibration text 300mV
          scope_show_calibrating_300mV_text();

          //Signal calibration 300mV
          calibrationopen = 3; 
      }
      
      //Check on calibrating_300mV text opened and OK touched
      else if((calibrationopen == 3) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
      { 
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //GO calibration 300mV for settings calibrationopen = 3;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 300mV
            if (!calibrationfail) scope_show_calibrating_600mV_text();
      }
      
      //Check on calibrating_600mV text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 4) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 600mV for settings calibrationopen = 4;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 300mV
            if (!calibrationfail) scope_show_calibrating_1_5V_text();
            }
      
      //Check on calibrating_1.5V text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 5) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 1.5V for settings calibrationopen = 5;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 300mV
            if (!calibrationfail) scope_show_calibrating_3V_text();
            }
      
      //Check on calibrating 3V text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 6) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 3V for settings calibrationopen = 6;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 300mV
            if (!calibrationfail) scope_show_calibrating_7_5V_text();
            }
      
      //Check on calibrating 7.5V text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 7) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 7.5V for settings calibrationopen = 7;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 15V
            if (!calibrationfail) scope_show_calibrating_15V_text();
            }
      
      //Check on calibrating 15V text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 8) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 15V for settings calibrationopen = 8;
            scope_input_calibration();
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            if (calibrationfail)
                //Show the calibration FAILED text
                scope_show_Input_calibration_fail();
            else
                {
                //Save input_calibration data do SDcart
                scope_save_input_calibration_data();
                //Show the calibration successful text
                scope_show_Input_calibration_done();  
                }
            } 
      
      //-**************************************************************************************************************
      //Check on calibration done text opened and being touched
      else if((calibrationopen == 9) && (xtouch >= 395) && (xtouch <= 580) && (ytouch >= 223) && (ytouch <= 280))  //505    
        {
        //Nothing to do here so wait until touch is released
        tp_i2c_wait_for_touch_release();
        }
      else
      {
        //Close any of the menus if open
        close_open_menus(1);

        //Touch outside the menu so wait until touch is released and then quit
        tp_i2c_wait_for_touch_release();
        
        return;
      }
    } 
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.00y5: channel menu items without meaning in the frequency response / spectrum view: dimmed and blocked.
//Bode: channel on/off (the sweep needs both), FFT, Invert (turns the phase by 180 degrees), V/A, 50 %, MATH, and REF
//of CH1; spectrum: FFT, Invert, MATH, and REF of a channel that is not shown. AC/DC, probe and V/div stay (V/div in
//Bode with CH range Manual only).
static PCHANNELSETTINGS chmenu_settings;

int chmenu_blocked(int item)
{
  int bode = bode_is_active() && !scopesettings.waveviewmode;
  int spec = spectrum_is_active() && !scopesettings.waveviewmode;
  int ch   = (chmenu_settings == &scopesettings.channel2) ? 1 : 0;

  switch(item)
  {
    case CHI_ENABLE:
    case CHI_VA:
    case CHI_50:     return(bode);
    //case CHI_FFT:    return(0);     //v1.00z3: the FFT row is gone, nothing to dim
    case CHI_FFT:    return(bode || spec || scope_roll_ui());     //v1.01a2: the row is "Decode I2C" now
    case CHI_MATH:   return(bode || spec || scope_roll_ui());     //v1.00z1: not in the logger roll either
    case CHI_INVERT: return(bode || spec);
    case CHI_REF:    return((bode && (ch == 0)) || (spec && !spectrum_ref_channel_ok(ch)));
    default:         return(0);
  }
}

void chmenu_dim(PCHANNELSETTINGS settings)
{
  uint32 x = settings->menuxpos;

  chmenu_settings = settings;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);

  if(chmenu_blocked(CHI_ENABLE)) display_dim_rect(x + 4, CH_MENU_YPOS + 4, 166, 52);
  if(chmenu_blocked(CHI_FFT))    display_dim_rect(x + 4, CH_MENU_YPOS + 60, 166, 52);
  if(chmenu_blocked(CHI_INVERT)) display_dim_rect(x + 4, CH_MENU_YPOS + 116, 166, 52);
  if(chmenu_blocked(CHI_VA))     display_dim_rect(x + 4, CH_MENU_YPOS + 228, 166, 52);
  if(chmenu_blocked(CHI_50))     display_dim_rect(x + 276, CH_MENU_YPOS + 286, 60, 44);
  if(chmenu_blocked(CHI_MATH))   display_dim_rect(x + 350, CH_MENU_YPOS + 52, 61, 41);
  if(chmenu_blocked(CHI_REF))    display_dim_rect(x + 350, CH_MENU_YPOS + 6, 61, 41);
}

void handle_channel_menu_touch(PCHANNELSETTINGS settings)
{
  uint32 i,j,x,y;

  //v1.00y5: items without meaning in this view dimmed
  chmenu_dim(settings);
  
  //If ref function is enable automatic open ref menu
  //if (settings->ref1||settings->ref2||settings->ref3||settings->ref4)  
  //if((scopesettings.ch_ref1.enable)||(scopesettings.ch_ref2.enable)||(scopesettings.ch_ref3.enable)||(scopesettings.ch_ref4.enable))
  //v1.00y3: not in the frequency response / spectrum views (they have their own reference curves)
  if(!bode_is_active() && !spectrum_is_active() &&
    (((settings->color == CHANNEL1_COLOR)&&((scopesettings.ref1)||(scopesettings.ref2)||(scopesettings.ref3)||(scopesettings.ref4)))||
    ((settings->color == CHANNEL2_COLOR)&&((scopesettings.ref5)||(scopesettings.ref6)||(scopesettings.ref7)||(scopesettings.ref8)))))
    { 
      refmenuopen = 1; 
      //Set this item active
      scope_channel_ref_menu_item(settings, 1);
      //Show the screen ref menu
      scope_channel_open_ref_menu(settings);
    } 
    //If math function is enable automatic open math menu
    //else if (mathmode) 
    else if (mathmode && !chmenu_blocked(CHI_MATH))     //v1.00y5: not in Bode / spectrum
    { 
      mathmenuopen = 1; 
      //Set this item active
      scope_channel_math_menu_item(settings, 1);
      //Show the screen math menu
      scope_channel_open_math_menu(settings);
    } 
    
  //Stay in the menu as long as there is no touch outside the menu
  while(1)
  {
    //Scan the touch panel for touch
    tp_i2c_read_status();

    //Check if there is touch
    if(havetouch)
    {
 /*          
  xtouch_tmp=xtouch-settings->menuxpos;
  ytouch_tmp=ytouch-CH_MENU_YPOS;   
  scope_test_TP();
   */     
      //Check if touch within the menu field
      if((xtouch >= settings->menuxpos) && (xtouch <= settings->menuxpos + CH_MENU_WIDTH) && (ytouch >= CH_MENU_YPOS) && (ytouch <= CH_MENU_YPOS + CH_MENU_HEIGHT))
      {
        //Check on channel enable or disable
        if((ytouch >= CH_MENU_YPOS + 15) && (ytouch <= CH_MENU_YPOS + 50) && !chmenu_blocked(CHI_ENABLE))  //15 45   v1.00y5: not in Bode
        {
          //Check on enable
          if((xtouch >= settings->menuxpos + 80) && (xtouch <= settings->menuxpos + 155))//78 162
          {
            //Toggle the channel enable
            settings->enable ^= 1;

            //Update the trigger channel selection in the FPGA as needed
            fpga_swap_trigger_channel();

            //Set the trigger vertical position to match the trigger channel position
            scope_calculate_trigger_vertical_position();
            
            //Display this
            scope_channel_enable_select(settings);
            scope_channel_settings(settings, 0);
            scope_trigger_settings(0);
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
          }
        } 
        //Check on fft enable or disable
        //else if((ytouch >= CH_MENU_YPOS + 75) && (ytouch <= CH_MENU_YPOS + 110) && !chmenu_blocked(CHI_FFT))    //78-100   v1.00y5: not in Bode / spectrum
        //v1.00z3: "Open FFT" removed: the row does nothing
        //v1.01a2: the row is "Decode I2C" (SDA = CH1, SCL = CH2; the same switch in both channel menus)
        //v1.01b6: Decode and its switch removed from the channel menus (CTRL has the decoder buttons): the row does nothing
        else if((ytouch >= CH_MENU_YPOS + 75) && (ytouch <= CH_MENU_YPOS + 110) && !chmenu_blocked(CHI_FFT))
        {
          tp_i2c_wait_for_touch_release();
        }
#if 0     //v1.01b6
        else if((ytouch >= CH_MENU_YPOS + 75) && (ytouch <= CH_MENU_YPOS + 110) && !chmenu_blocked(CHI_FFT))
        {
          //v1.01a3: a tap on the text opens the decoder's window
          if(xtouch < settings->menuxpos + 80)
          {
            scope_i2c_settings_window();
            scope_channel_i2c_select(settings);     //v1.01b1: the protocol's name may have changed
          }
          //Check on enable
          else if((xtouch >= settings->menuxpos + 80) && (xtouch <= settings->menuxpos + 155))   //
          {
            //Toggle the FFTenable
            //settings->fftenable ^= 1;
            scope_i2c_enabled ^= 1;

            //Display this
            //scope_channel_fft_show(settings);
            scope_channel_i2c_select(settings);
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();

            //v1.01b2: switched on: its window at once
            if(scope_i2c_enabled)
            {
              scope_i2c_settings_window();
              scope_channel_i2c_select(settings);
            }
          }
        }
#endif
        //Check on invert channel
        else if((ytouch >= CH_MENU_YPOS + 125) && (ytouch <= CH_MENU_YPOS + 165) && !chmenu_blocked(CHI_INVERT))// && (scopesettings.waveviewmode == 0)) //140 170   v1.00y5: not in Bode / spectrum
        {
          //Check on invert channel
          if((xtouch >= settings->menuxpos + 80) && (xtouch <= settings->menuxpos + 155))//78 162
          {
            //Toggle the channel enable
            settings->invert ^= 1;

            //v1.01h9: the trigger level goes to the FPGA mirrored with invert, the edge may change too
            fpga_set_trigger_edge();
            fpga_set_trigger_level();
            
            //Display this
            //scope_channel_enable_select(settings);
            scope_channel_invert_select(settings);
            scope_channel_settings(settings, 0);
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
          }
        }

        //Check on coupling DC or AD, and in normal view mode
        else if((ytouch >= CH_MENU_YPOS + 180) && (ytouch <= CH_MENU_YPOS + 220))// && (scopesettings.waveviewmode == 0)) //140 170
        {
          //Check on DC coupling
          if((xtouch >= settings->menuxpos + 78) && (xtouch <= settings->menuxpos + 110) && (!scopesettings.waveviewmode))
          {
            //v1.01f2: back from AC: the DC offset kept when AC was chosen (as the voltage, for the current range)
            if(settings->coupling)
              scope_dc_offset_restore(settings);

            //Set the channel to DC coupling
            settings->coupling = 0;

            //Update the FPGA
            fpga_set_channel_coupling(settings);
            fpga_set_channel_offset(settings);

            //Display this
            scope_channel_coupling_select(settings);
            scope_channel_settings(settings, 0);

            //v1.01f2: the Offset buttons grey in AC, normal in DC
            if(scopesettings.rightmenustate == 1)
              scope_channel_sensitivity_control(settings, 0, 0);
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
          }
          //Check on AC coupling
          else if((xtouch >= settings->menuxpos + 130) && (xtouch <= settings->menuxpos + 162) && (!scopesettings.waveviewmode))
          {
            //v1.01f2: the DC offset is kept for the way back to DC
            if(!settings->coupling)
              scope_dc_offset_keep(settings);

            //Set the channel to AC coupling
            settings->coupling = 1;
            
            //Set the channel to dcoffset = 0
            settings->dcoffset = 0;

            //Update the FPGA
            fpga_set_channel_coupling(settings);
            fpga_set_channel_offset(settings);

            //Display this
            scope_channel_coupling_select(settings);
            scope_channel_settings(settings, 0);

            //v1.01f2: the Offset buttons grey in AC, normal in DC
            if(scopesettings.rightmenustate == 1)
              scope_channel_sensitivity_control(settings, 0, 0);
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
          }
        //}
        
         /*          
        //Check on 50%
         if((xtouch >= settings->menuxpos + 270 ) && (xtouch <= settings->menuxpos + 320 ))//6232-282//4
            {
            //Check if channel is 1 (0) or 2 (1) and trigger channel 1 or channel 2 and long mode with trigger or short mode
            //if(((scopesettings.triggerchannel == 0) && (settings->color == YELLOW_COLOR )&&((!scopesettings.long_mode)||(scopesettings.triggermode)))
             //  ||((scopesettings.triggerchannel == 1) && (settings->color == BLUE_COLOR )&&((!scopesettings.long_mode)||(scopesettings.triggermode))))
              if((((!scopesettings.long_mode)||(scopesettings.triggermode))))
                {
              
                  if(settings->color == CHANNEL1_COLOR) scopesettings.triggerchannel = 0; else scopesettings.triggerchannel = 1;


                  //Use the channel center value as trigger level
                  scope_do_50_percent_trigger_setup();
                  scope_trigger_text_show();     //v1.01i1: the level line and its voltage for 1.5 s

                  //flag - button 50% is touched
                  trigger50 = 1;

                  //Display this
                  scope_channel_sensitivity_select(settings);

                  //Display this on trigger button
                  scope_trigger_settings(0);

                  //Wait until touch is released
                  tp_i2c_wait_for_touch_release();
                }
            }
          */
        }//end else if coupling DC or AD, and in normal view mode
           
          //------------------
        
        //Check on V_A mode setting, and in normal view mode
        else if((ytouch >= CH_MENU_YPOS + 240) && (ytouch <= CH_MENU_YPOS + 275) && !chmenu_blocked(CHI_VA))// && (scopesettings.waveviewmode == 0)) //200 230   v1.00y5: V/A and 50 % not in Bode
        {
          //Check on V
          if((xtouch >= settings->menuxpos + 75) && (xtouch <= settings->menuxpos + 105) && (!scopesettings.waveviewmode))
          {
            //Switch to V
            settings->V_A = 0;

            //Display this
            //scope_channel_probe_magnification_select(settings);
            scope_channel_VA_select(settings);
            scope_channel_settings(settings, 0);
            scope_channel_sensitivity_select(settings);
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
          }
          //Check on A
          else if((xtouch >= settings->menuxpos + 130) && (xtouch <= settings->menuxpos + 150) && (!scopesettings.waveviewmode))
          {
            //Switch to A
            settings->V_A = 1;

            //Display this
            //scope_channel_probe_magnification_select(settings);
            scope_channel_VA_select(settings);
            scope_channel_settings(settings, 0);
            scope_channel_sensitivity_select(settings);
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
          }       
        }
        //Check on probe magnification setting, and in normal view mode
        else if((ytouch >= CH_MENU_YPOS + 300) && (ytouch <= CH_MENU_YPOS + 335))// && (scopesettings.waveviewmode == 0))//260-290
        {
          //Check on 0.5x
          if((xtouch >= settings->menuxpos + 70) && (xtouch <= settings->menuxpos + 90) && (!scopesettings.waveviewmode))
          {
            //Enable the channel
            settings->magnification = 0;

            //Display this
            scope_channel_probe_magnification_select(settings);
            scope_channel_settings(settings, 0);
            scope_channel_sensitivity_select(settings);
          }
          //Check on 1x
          else if((xtouch >= settings->menuxpos + 100) && (xtouch <= settings->menuxpos + 120) && (!scopesettings.waveviewmode))
          {
            //Disable the channel
            settings->magnification = 1;

            //Display this
            scope_channel_probe_magnification_select(settings);
            scope_channel_settings(settings, 0);
            scope_channel_sensitivity_select(settings);
          }
          //Check on 10x
          else if((xtouch >= settings->menuxpos + 130) && (xtouch <= settings->menuxpos + 150) && (!scopesettings.waveviewmode))
          {
            //Disable the channel
            settings->magnification = 2;

            //Display this
            scope_channel_probe_magnification_select(settings);
            scope_channel_settings(settings, 0);
            scope_channel_sensitivity_select(settings);
          }
          //Check on 20x
          else if((xtouch >= settings->menuxpos + 160) && (xtouch <= settings->menuxpos + 180) && (!scopesettings.waveviewmode))
          {
            //Disable the channel
            settings->magnification = 3;

            //Display this
            scope_channel_probe_magnification_select(settings);
            scope_channel_settings(settings, 0);
            scope_channel_sensitivity_select(settings);
          }
          //Check on 50x
          else if((xtouch >= settings->menuxpos + 190) && (xtouch <= settings->menuxpos + 210) && (!scopesettings.waveviewmode))
          {
            //Disable the channel
            settings->magnification = 4;

            //Display this
            scope_channel_probe_magnification_select(settings);
            scope_channel_settings(settings, 0);
            scope_channel_sensitivity_select(settings);
          }
          //Check on 100x
          else if((xtouch >= settings->menuxpos + 220) && (xtouch <= settings->menuxpos + 240) && (!scopesettings.waveviewmode))
          {
            //Disable the channel
            settings->magnification = 5;

            //Display this
            scope_channel_probe_magnification_select(settings);
            scope_channel_settings(settings, 0);
            scope_channel_sensitivity_select(settings);
          }
          //Check on 1000x
          else if((xtouch >= settings->menuxpos + 250) && (xtouch <= settings->menuxpos + 270) && (!scopesettings.waveviewmode))
          {
            //Disable the channel
            settings->magnification = 6;

            //Display this
            scope_channel_probe_magnification_select(settings);
            scope_channel_settings(settings, 0);
            scope_channel_sensitivity_select(settings);
          }
          
         //Check on 50%
          else if((xtouch >= settings->menuxpos + 280 ) && (xtouch <= settings->menuxpos + 330 ) && !chmenu_blocked(CHI_50))//270-320//6232-282//4   v1.00y5: not in Bode
          {
          //Check if channel is 1 (0) or 2 (1) and trigger channel 1 or channel 2 and long mode with trigger or short mode
          //if(((scopesettings.triggerchannel == 0) && (settings->color == YELLOW_COLOR )&&((!scopesettings.long_mode)||(scopesettings.triggermode)))
          //  ||((scopesettings.triggerchannel == 1) && (settings->color == BLUE_COLOR )&&((!scopesettings.long_mode)||(scopesettings.triggermode))))
            if((((!scopesettings.long_mode)||(scopesettings.triggermode))))
              {    
                //switch (select) trigger according to current channel
                if(settings->color == CHANNEL1_COLOR) scopesettings.triggerchannel = 0; else scopesettings.triggerchannel = 1;

                //Use the channel center value as trigger level
                scope_do_50_percent_trigger_setup();
                scope_trigger_text_show();     //v1.01i1: the level line and its voltage for 1.5 s

                //flag - button 50% is touched
                trigger50 = 1;

                //Display this
                scope_channel_sensitivity_select(settings);

                //Display this on trigger button
                scope_trigger_settings(0);

                //Wait until touch is released
                //tp_i2c_wait_for_touch_release();
              }
          }
          
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
        
        }
              //************************************************************************************************
          
        //Check on sensitivity set
        //v1.00y3: in the frequency response view only with CH range Manual (Auto sets the V/div itself)
        if((ytouch >= CH_MENU_YPOS) && (ytouch <= CH_MENU_YPOS + 280) && (xtouch >= settings->menuxpos + 190) && (xtouch <= settings->menuxpos + 330)
           && !(bode_is_active() && !bode_range_manual()))//skontrolovat 190 az 330
        {
            //------------------ acquisition_speed_texts start ------------------
            //Check on the different bounding boxes for the separate settings
            //Clear the boxes for the not selected items
            for(i=0;i<7;i++)//12 //7
            {
                if (i<6) {x = 178;j=i;} else {x = 261;j=i-6;}//178 260 -6//<4 177*258
                y = (j * 46) + 6;    //3 *56+8
    
                //Calculate the coordinates for this setting
                x = x + settings->menuxpos;
                y = y + CH_MENU_YPOS;

                //Check if touch within this bounding box
                if((xtouch >= x) && (xtouch <= x + 76) && (ytouch >= y) && (ytouch <= y + 40))
                {                  
                  //v1.01i1: the range before, for Keep trigger level in volts
                  uint32 oldvdiv = settings->displayvoltperdiv;

                  //Set voltperdiv 
                  settings->displayvoltperdiv = 6-i;

                  //Set voltperdiv in FPGA Only update the FPGA in run mode
                  //For waveform view mode the stop state is forced and can't be changed
                  if(scopesettings.runstate) match_volt_per_div_settings(settings);//ok

                  //v1.01i1: Keep trigger level in volts
                  scope_trigger_keep_volts(settings, oldvdiv);

                  //Display this
                  scope_channel_settings(settings, 0);
                  scope_channel_sensitivity_select(settings);
                  break;
                }
            }
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
        }
                
        //************************************************************************************************
     
        //Check on 
        if(channelmenuopen && (xtouch >= settings->menuxpos + 350) && (xtouch <= settings->menuxpos + CH_MENU_WIDTH) && (!scopesettings.waveviewmode))
        { 
          //Check on REF menu button, and in normal view mode
          //v1.00y3: in the frequency response view REF of CH2 (the output), in the spectrum view REF of a shown
          //channel opens the reference curves panel of that view; afterwards the menu closes and the view is drawn
          //again with the references
          if((ytouch >= CH_MENU_YPOS + 6) && (ytouch <= CH_MENU_YPOS + 46) && (bode_is_active() || spectrum_is_active()))
          {
            int ch = (settings == &scopesettings.channel2) ? 1 : 0;

            tp_i2c_wait_for_touch_release();

            if(bode_is_active() ? (ch == 1) : spectrum_ref_channel_ok(ch))
            {
              close_open_channel_menus(settings, 0);
              scope_channel_ref_menu_item(settings, 1);

              if(bode_is_active())
                bode_ref_panel(settings->menuxpos + CH_REF_MENU_XPOS);
              else
                spectrum_ref_panel(settings->menuxpos + CH_REF_MENU_XPOS, ch);

              scope_channel_ref_menu_item(settings, 0);
              close_open_channel_menus(settings, 1);
              scope_display_trace_data();
              return;
            }
          }
          else if((ytouch >= CH_MENU_YPOS + 6) && (ytouch <= CH_MENU_YPOS + 46))// && (scopesettings.waveviewmode == 0)) //200 230
          {
            //Check if already open
            if(refmenuopen == 0)
            {
              //Close any of the sub menus if open
              close_open_channel_menus(settings, 0);
              
              //Set this item active
              scope_channel_ref_menu_item(settings, 1);
              
              //Wait until touch is released
              tp_i2c_wait_for_touch_release();
              
              //Save the screen under the menu
              display_set_destination_buffer(displaybuffer2);
              display_copy_rect_from_screen(settings->menuxpos + CH_REF_MENU_XPOS, CH_REF_MENU_YPOS, CH_REF_MENU_WIDTH, CH_REF_MENU_HEIGHT);
            
              //Show the screen ref menu
              scope_channel_open_ref_menu(settings);
              
              //Signal the REF menu is opened
              refmenuopen = 1;         
            }
          }
          //Check on MATH menu button, and in normal view mode
          else if((ytouch >= CH_MENU_YPOS + 52) && (ytouch <= CH_MENU_YPOS + 92) && !chmenu_blocked(CHI_MATH))// && (scopesettings.waveviewmode == 0)) //200 230   v1.00y5: not in Bode / spectrum
          {
            //Check if already open
            if(mathmenuopen == 0)
            {
              //Close any of the sub menus if open
              close_open_channel_menus(settings, 0);
              
              //Set this item active
              scope_channel_math_menu_item(settings, 1);
              
              //Wait until touch is released
              tp_i2c_wait_for_touch_release();
              
              //Save the screen under the menu
              display_set_destination_buffer(displaybuffer2);
              display_copy_rect_from_screen(settings->menuxpos + CH_MATH_MENU_XPOS, CH_MATH_MENU_YPOS, CH_MATH_MENU_WIDTH, CH_MATH_MENU_HEIGHT);
            
              //Show the screen math menu
              scope_channel_open_math_menu(settings);
              
              //Signal the REF menu is opened
              mathmenuopen = 1;    
            }   
          }
        //Wait until touch is released
        tp_i2c_wait_for_touch_release();
          //---------------------------
        } //else close_open_channel_menus(settings, 0); //Close any of the sub menus if open (ref menu or math menu)
      } //tu konci X a Y plocha menu kanalov uvedene v prvom IF
         //************************************************************************************************
       
      //Check on  menu
      
      else if(refmenuopen && (xtouch >= CH_REF_MENU_XPOS) && (xtouch <= (CH_REF_MENU_XPOS + 70))
          &&(ytouch >= CH_REF_MENU_YPOS) && (ytouch <= CH_REF_MENU_YPOS + CH_REF_MENU_HEIGHT))
          //if(mathmenuopen && (xtouch >= settings->menuxpos+380) && (xtouch <= (settings->menuxpos + 500)))// && (!scopesettings.waveviewmode))
        //if(mathmenuopen && (xtouch >= settings->menuxpos) && (xtouch <= settings->menuxpos + 550))// && (!scopesettings.waveviewmode))
      { 
        //Check on REF1 button, and in normal view mode
        if((ytouch >= CH_REF_MENU_YPOS + 6) && (ytouch <= CH_REF_MENU_YPOS + 46))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //Toggle the ref1

          //scopesettings.ch_ref1.enable ^= 1;
          if(settings->color == CHANNEL1_COLOR)  scopesettings.ref1 ^= 1;
            else scopesettings.ref5 ^= 1;
                
          //Display this
          scope_channel_ref_select(settings);
          //scope_channel_ref_select(settings, &scopesettings.ch1_ref1);//&scopesettings.channel1
              
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
          //Check on REF2 button, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 52) && (ytouch <= CH_REF_MENU_YPOS + 92))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //Toggle the ref2
          if(settings->color == CHANNEL1_COLOR)  scopesettings.ref2 ^= 1;
            else scopesettings.ref6 ^= 1;
                          
          //Display this
          scope_channel_ref_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
        //Check on REF3 button, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 98) && (ytouch <= CH_REF_MENU_YPOS + 138))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //Toggle the ref3
          if(settings->color == CHANNEL1_COLOR)  scopesettings.ref3 ^= 1;
            else scopesettings.ref7 ^= 1;
       
          //Display this
          scope_channel_ref_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
        //Check on REF4 button, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 144) && (ytouch <= CH_REF_MENU_YPOS + 184))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //Toggle the ref4
          if(settings->color == CHANNEL1_COLOR)  scopesettings.ref4 ^= 1;
            else scopesettings.ref8 ^= 1;
                         
          //Display this
          scope_channel_ref_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
        //Check on OFF ALL button, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 190) && (ytouch <= CH_REF_MENU_YPOS + 230))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //set All REF to OFF
          if(settings->color == CHANNEL1_COLOR) {scopesettings.ref1 = 0; scopesettings.ref2 = 0; scopesettings.ref3 = 0; scopesettings.ref4 = 0;}
          else { scopesettings.ref5 = 0; scopesettings.ref6 = 0; scopesettings.ref7 = 0; scopesettings.ref8 = 0; }

          //Display this
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_COPYtoREF1_item(settings, 0);
          scope_channel_COPYtoREF2_item(settings, 0);
          scope_channel_COPYtoREF3_item(settings, 0);
          scope_channel_COPYtoREF4_item(settings, 0);
          
          scope_channel_LOADtoREF1_item(settings, 0);
          scope_channel_LOADtoREF2_item(settings, 0);
          scope_channel_LOADtoREF3_item(settings, 0);
          scope_channel_LOADtoREF4_item(settings, 0);

          scope_channel_ref_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
          
          //---------------------------
      }
  
      else if(refmenuopen && (xtouch >= CH_REF_MENU_XPOS + 70) && (xtouch <= (CH_REF_MENU_XPOS + 140))
          &&(ytouch >= CH_REF_MENU_YPOS) && (ytouch <= CH_REF_MENU_YPOS + CH_REF_MENU_HEIGHT))
          //if(mathmenuopen && (xtouch >= settings->menuxpos+380) && (xtouch <= (settings->menuxpos + 500)))// && (!scopesettings.waveviewmode))
        //if(mathmenuopen && (xtouch >= settings->menuxpos) && (xtouch <= settings->menuxpos + 550))// && (!scopesettings.waveviewmode))
      { 
        //Check on CHx copy to REF1, and in normal view mode
        if((ytouch >= CH_REF_MENU_YPOS + 6) && (ytouch <= CH_REF_MENU_YPOS + 46))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //For now just copy the settings to the given struct
          if(settings->color == CHANNEL1_COLOR) { copy_ch_to_ref(&scopesettings.ch_ref1, settings, ref1_tracebuffer); scopesettings.ref1 = 1; }
            else { copy_ch_to_ref(&scopesettings.ch_ref5, settings, ref5_tracebuffer); scopesettings.ref5 = 1; }
                
          //Display this
          scope_channel_COPYtoREF1_item(settings, 1);
          
          //Display this
          scope_channel_ref_select(settings);
                   
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
          
          //Display this
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_LOADtoREF1_item(settings, 0);
          scope_channel_COPYtoREF1_item(settings, 2);
        }
          //Check on CHx copy to REF2, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 52) && (ytouch <= CH_REF_MENU_YPOS + 92))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //For now just copy the settings to the given struct
          if(settings->color == CHANNEL1_COLOR) { copy_ch_to_ref(&scopesettings.ch_ref2, settings, ref2_tracebuffer); scopesettings.ref2 = 1; }
            else { copy_ch_to_ref(&scopesettings.ch_ref6, settings, ref6_tracebuffer); scopesettings.ref6 = 1; }
                
          //Display this
          scope_channel_COPYtoREF2_item(settings, 1);
          
          //Display this
          scope_channel_ref_select(settings);
         
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
          
          //Display this
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_LOADtoREF2_item(settings, 0);
          scope_channel_COPYtoREF2_item(settings, 2);
        }
        //Check on CHx copy to REF3, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 98) && (ytouch <= CH_REF_MENU_YPOS + 138))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //For now just copy the settings to the given struct
          if(settings->color == CHANNEL1_COLOR) { copy_ch_to_ref(&scopesettings.ch_ref3, settings, ref3_tracebuffer); scopesettings.ref3 = 1; }
            else { copy_ch_to_ref(&scopesettings.ch_ref7, settings, ref7_tracebuffer); scopesettings.ref7 = 1; }
                
          //Display this
          scope_channel_COPYtoREF3_item(settings, 1);
          
          //Display this
          scope_channel_ref_select(settings);
          scope_channel_SAVE_REF_ALL_item(settings, 0);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
          
          //Display this
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_LOADtoREF3_item(settings, 0);
          scope_channel_COPYtoREF3_item(settings, 2);
        }
        //Check on CHx copy to REF4, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 144) && (ytouch <= CH_REF_MENU_YPOS + 184))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //For now just copy the settings to the given struct
          if(settings->color == CHANNEL1_COLOR) { copy_ch_to_ref(&scopesettings.ch_ref4, settings, ref4_tracebuffer); scopesettings.ref4 = 1; }
            else { copy_ch_to_ref(&scopesettings.ch_ref8, settings, ref8_tracebuffer); scopesettings.ref8 = 1; }
                         
          //Display this
          scope_channel_COPYtoREF4_item(settings, 1);
          
          //Display this
          scope_channel_ref_select(settings);
          scope_channel_SAVE_REF_ALL_item(settings, 0);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();  
          
          //Display this
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_LOADtoREF4_item(settings, 0);
          scope_channel_COPYtoREF4_item(settings, 2);
          
        }
        //Check on CLEAR ALL ref button, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 190) && (ytouch <= CH_REF_MENU_YPOS + 230))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          if(settings->color == CHANNEL1_COLOR) 
          {
            //For now clear buffers REF1 to REF4
            //memset(ref1_tracebuffer, 128, sizeof(ref1_tracebuffer));
            memset(scopesettings.ch_ref1.tracebuffer, 128, MAX_SAMPLE_BUFFER_SIZE);
            memset(scopesettings.ch_ref2.tracebuffer, 128, MAX_SAMPLE_BUFFER_SIZE);
            memset(scopesettings.ch_ref3.tracebuffer, 128, MAX_SAMPLE_BUFFER_SIZE);
            memset(scopesettings.ch_ref4.tracebuffer, 128, MAX_SAMPLE_BUFFER_SIZE);
            
            scopesettings.ch_ref1.traceposition = 225;
            scopesettings.ch_ref2.traceposition = 265;
            scopesettings.ch_ref3.traceposition = 305;
            scopesettings.ch_ref4.traceposition = 345;
            
            scopesettings.ref1 = 0; scopesettings.ref2 = 0; scopesettings.ref3 = 0; scopesettings.ref4 = 0; 
          }
          else
          {
            //For now clear buffers REF5 to REF8
            memset(scopesettings.ch_ref5.tracebuffer, 128, MAX_SAMPLE_BUFFER_SIZE);
            memset(scopesettings.ch_ref6.tracebuffer, 128, MAX_SAMPLE_BUFFER_SIZE);
            memset(scopesettings.ch_ref7.tracebuffer, 128, MAX_SAMPLE_BUFFER_SIZE);
            memset(scopesettings.ch_ref8.tracebuffer, 128, MAX_SAMPLE_BUFFER_SIZE); 
            
            scopesettings.ch_ref5.traceposition =  25;//145;//25;
            scopesettings.ch_ref6.traceposition =  65;//105;//50;
            scopesettings.ch_ref7.traceposition = 105;//65;//100;
            scopesettings.ch_ref8.traceposition = 145;//25;//150;

            scopesettings.ref5 = 0; scopesettings.ref6 = 0; scopesettings.ref7 = 0; scopesettings.ref8 = 0;       
          }
                
          //Display this
          scope_channel_CLEAR_REF_ALL_item(settings, 1);
          scope_channel_ref_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();  
          
                    
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_COPYtoREF1_item(settings, 0);
          scope_channel_COPYtoREF2_item(settings, 0);
          scope_channel_COPYtoREF3_item(settings, 0);
          scope_channel_COPYtoREF4_item(settings, 0);
          
          scope_channel_LOADtoREF1_item(settings, 0);
          scope_channel_LOADtoREF2_item(settings, 0);
          scope_channel_LOADtoREF3_item(settings, 0);
          scope_channel_LOADtoREF4_item(settings, 0);
          
          scope_channel_CLEAR_REF_ALL_item(settings, 2);
        } 
          
          //---------------------------
      }
      
      else if(refmenuopen && (xtouch >= CH_REF_MENU_XPOS + 140) && (xtouch <= (CH_REF_MENU_XPOS + 210))
          &&(ytouch >= CH_REF_MENU_YPOS) && (ytouch <= CH_REF_MENU_YPOS + CH_REF_MENU_HEIGHT))
          //if(mathmenuopen && (xtouch >= settings->menuxpos+380) && (xtouch <= (settings->menuxpos + 500)))// && (!scopesettings.waveviewmode))
        //if(mathmenuopen && (xtouch >= settings->menuxpos) && (xtouch <= settings->menuxpos + 550))// && (!scopesettings.waveviewmode))
      { 
        //Check on CHx copy to REF1, and in normal view mode
        if((ytouch >= CH_REF_MENU_YPOS + 6) && (ytouch <= CH_REF_MENU_YPOS + 46))// && (scopesettings.waveviewmode == 0)) //200 230
        {                
          //Display this
          scope_channel_LOADtoREF1_item(settings, 1);
          
          //Load data from file 1.ref to buffer ref1
          if(settings->color == CHANNEL1_COLOR) { scope_load_REFx_item_file(1); scopesettings.ref1 = 1; }
            else { scope_load_REFx_item_file(5); scopesettings.ref5 = 1; }
          
          //Display this
          scope_channel_ref_select(settings);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
              
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
          
          //Display this
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_COPYtoREF1_item(settings, 0);
          scope_channel_LOADtoREF1_item(settings, 2);
        }
          //Check on CHx copy to REF2, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 52) && (ytouch <= CH_REF_MENU_YPOS + 92))// && (scopesettings.waveviewmode == 0)) //200 230
        {            
          //Display this
          scope_channel_LOADtoREF2_item(settings, 1);
          
          //Load data from file 2.ref to buffer ref2
          if(settings->color == CHANNEL1_COLOR) { scope_load_REFx_item_file(2); scopesettings.ref2 = 1; }
            else { scope_load_REFx_item_file(6); scopesettings.ref6 = 1; }
          
          //Display this
          scope_channel_ref_select(settings);
          scope_channel_SAVE_REF_ALL_item(settings, 0);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
          
          //Display this
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_COPYtoREF2_item(settings, 0);
          scope_channel_LOADtoREF2_item(settings, 2);
        }
        //Check on CHx copy to REF3, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 98) && (ytouch <= CH_REF_MENU_YPOS + 138))// && (scopesettings.waveviewmode == 0)) //200 230
        {                
          //Display this
          scope_channel_LOADtoREF3_item(settings, 1);
          
          //Load data from file 3.ref to buffer ref3
          if(settings->color == CHANNEL1_COLOR) { scope_load_REFx_item_file(3); scopesettings.ref3 = 1; }
            else { scope_load_REFx_item_file(7); scopesettings.ref7 = 1; }
          
          //Display this
          scope_channel_ref_select(settings);
          scope_channel_SAVE_REF_ALL_item(settings, 0);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
          
          //Display this
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_COPYtoREF3_item(settings, 0);
          scope_channel_LOADtoREF3_item(settings, 2);
        }
        //Check on CHx copy to REF4, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 144) && (ytouch <= CH_REF_MENU_YPOS + 184))// && (scopesettings.waveviewmode == 0)) //200 230
        {           
          //Display this
          scope_channel_LOADtoREF4_item(settings, 1);
          //scope_channel_ref_select(settings);
          
          //Load data from file 4.ref to buffer ref4
          if(settings->color == CHANNEL1_COLOR) { scope_load_REFx_item_file(4); scopesettings.ref4 = 1; }
            else { scope_load_REFx_item_file(8); scopesettings.ref8 = 1; }
          
          //Display this
          scope_channel_ref_select(settings);
          scope_channel_SAVE_REF_ALL_item(settings, 0);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();  
          
          //Display this
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_LOAD_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_COPYtoREF4_item(settings, 0);
          scope_channel_LOADtoREF4_item(settings, 2);
        }
        //Check on Load all ref button, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 190) && (ytouch <= CH_REF_MENU_YPOS + 230))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          if(settings->color == CHANNEL1_COLOR)
          {
            //Load data from file x.ref to buffer refx (1-4)
            scope_load_REFx_item_file(1);
            scope_load_REFx_item_file(2);
            scope_load_REFx_item_file(3);
            scope_load_REFx_item_file(4);
            scopesettings.ref1 = 1;
            scopesettings.ref2 = 1;
            scopesettings.ref3 = 1;
            scopesettings.ref4 = 1;
          }
          else
          {
            //Load data from file x.ref to buffer refx (5-8)
            scope_load_REFx_item_file(5);
            scope_load_REFx_item_file(6);
            scope_load_REFx_item_file(7);
            scope_load_REFx_item_file(8);
            scopesettings.ref5 = 1;
            scopesettings.ref6 = 1;
            scopesettings.ref7 = 1;
            scopesettings.ref8 = 1;
          }
            
          //settings->ref1 = 1; settings->ref2 = 1; settings->ref3 = 1; settings->ref4 = 1;
          //scopesettings.ref1 = 1; scopesettings.ref2 = 1; scopesettings.ref3 = 1; scopesettings.ref4 = 1;
          //scopesettings.ch_ref1.enable = 1; scopesettings.ch_ref2.enable = 1; scopesettings.ch_ref3.enable = 1; scopesettings.ch_ref4.enable = 1;
                
          //Display this
          scope_channel_LOAD_REF_ALL_item(settings, 1);
          
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_SAVE_REF_ALL_item(settings, 0);
          
          scope_channel_COPYtoREF1_item(settings, 0);
          scope_channel_COPYtoREF2_item(settings, 0);
          scope_channel_COPYtoREF3_item(settings, 0);
          scope_channel_COPYtoREF4_item(settings, 0);
                    
          scope_channel_LOADtoREF1_item(settings, 0);
          scope_channel_LOADtoREF2_item(settings, 0);
          scope_channel_LOADtoREF3_item(settings, 0);
          scope_channel_LOADtoREF4_item(settings, 0);

          scope_channel_ref_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();  
          
          //Display this
          scope_channel_LOAD_REF_ALL_item(settings, 2);
        } 
          
          //---------------------------
      }//end else if
      
      else if(refmenuopen && (xtouch >= CH_REF_MENU_XPOS + 210) && (xtouch <= (CH_REF_MENU_XPOS + CH_REF_MENU_WIDTH))
          &&(ytouch >= CH_REF_MENU_YPOS) && (ytouch <= CH_REF_MENU_YPOS + CH_REF_MENU_HEIGHT))
          //if(mathmenuopen && (xtouch >= settings->menuxpos+380) && (xtouch <= (settings->menuxpos + 500)))// && (!scopesettings.waveviewmode))
        //if(mathmenuopen && (xtouch >= settings->menuxpos) && (xtouch <= settings->menuxpos + 550))// && (!scopesettings.waveviewmode))
      { 
        //Check on CHx copy to REF1, and in normal view mode
        if((ytouch >= CH_REF_MENU_YPOS + 6) && (ytouch <= CH_REF_MENU_YPOS + 46))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //For now just copy the settings to the given struct
          //memcpy(settings->ref1_tracebuffer, settings->tracebuffer, MAX_SAMPLE_BUFFER_SIZE);
                
          //Display this
          scope_channel_SAVE_REF1_item(settings, 1);
          
          //Save to file ref1
          if(settings->color == CHANNEL1_COLOR) scope_save_REFx_item_file(1); else scope_save_REFx_item_file(5);
              
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
          
          //Display this
          scope_channel_SAVE_REF1_item(settings, 0);
        }
          //Check on CHx copy to REF2, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 52) && (ytouch <= CH_REF_MENU_YPOS + 92))
        {
          //For now just copy the settings to the given struct
          //memcpy(settings->ref2_tracebuffer, settings->tracebuffer, MAX_SAMPLE_BUFFER_SIZE);
                
          //Display this
          scope_channel_SAVE_REF2_item(settings, 1);
          
          //Save to file ref2
          if(settings->color == CHANNEL1_COLOR) scope_save_REFx_item_file(2); else scope_save_REFx_item_file(6);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
          
          //Display this
          scope_channel_SAVE_REF2_item(settings, 0);
        }
        //Check on CHx copy to REF3, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 98) && (ytouch <= CH_REF_MENU_YPOS + 138))
        {
          //For now just copy the settings to the given struct
          //memcpy(settings->ref3_tracebuffer, settings->tracebuffer, MAX_SAMPLE_BUFFER_SIZE);
                
          //Display this
          scope_channel_SAVE_REF3_item(settings, 1);
          
          //Save to file ref3
          if(settings->color == CHANNEL1_COLOR) scope_save_REFx_item_file(3); else scope_save_REFx_item_file(7);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
          
          //Display this
          scope_channel_SAVE_REF3_item(settings, 0);
        }
        //Check on CHx copy to REF4, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 144) && (ytouch <= CH_REF_MENU_YPOS + 184))
        {
          //For now just copy the settings to the given struct
          //memcpy(settings->ref4_tracebuffer, settings->tracebuffer, MAX_SAMPLE_BUFFER_SIZE);
                
          //Display this
          scope_channel_SAVE_REF4_item(settings, 1);
          
          //Save to file ref4
          if(settings->color == CHANNEL1_COLOR) scope_save_REFx_item_file(4); else scope_save_REFx_item_file(8);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();  
          
          //Display this
          scope_channel_SAVE_REF4_item(settings, 0);
        }
        //Check on OFF button, and in normal view mode
        else if((ytouch >= CH_REF_MENU_YPOS + 190) && (ytouch <= CH_REF_MENU_YPOS + 230))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          if(settings->color == CHANNEL1_COLOR)
          {
            //Load data from file x.ref to buffer refx
            scope_save_REFx_item_file(1);
            scope_save_REFx_item_file(2);
            scope_save_REFx_item_file(3);
            scope_save_REFx_item_file(4);
          }
          else
          {
            //Load data from file x.ref to buffer refx
            scope_save_REFx_item_file(5);
            scope_save_REFx_item_file(6);
            scope_save_REFx_item_file(7);
            scope_save_REFx_item_file(8);
          }
          //settings->ref1 = 1; settings->ref2 = 1; settings->ref3 = 1; settings->ref4 = 1;
                
          //Display this
          scope_channel_SAVE_REF_ALL_item(settings, 1);
          
          scope_channel_ref_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();  
          
          //Show the screen math menu
          scope_channel_CLEAR_REF_ALL_item(settings, 0);
          scope_channel_LOAD_REF_ALL_item(settings, 0);
         
          //scope_channel_COPYtoREF1_item(settings, 0);
          //scope_channel_COPYtoREF2_item(settings, 0);
          //scope_channel_COPYtoREF3_item(settings, 0);
          //scope_channel_COPYtoREF4_item(settings, 0);
          
          //scope_channel_LOADtoREF1_item(settings, 0);
          //scope_channel_LOADtoREF2_item(settings, 0);
          //scope_channel_LOADtoREF3_item(settings, 0);
          //scope_channel_LOADtoREF4_item(settings, 0);
          
          scope_channel_SAVE_REF1_item(settings, 0);
          scope_channel_SAVE_REF2_item(settings, 0);
          scope_channel_SAVE_REF3_item(settings, 0);
          scope_channel_SAVE_REF4_item(settings, 0);
          
          scope_channel_SAVE_REF_ALL_item(settings, 2);
          
          
        } 
          
          //---------------------------
      }//end else if SAVE_REFx
      
      //Check on MATH menu
      //else if(mathmenuopen && (xtouch >= settings->menuxpos + CH_MENU_WIDTH) && (xtouch <= settings->menuxpos + CH_MENU_WIDTH + CH_MATH_MENU_WIDTH) && (!scopesettings.waveviewmode))
      else if(mathmenuopen && (xtouch >= CH_MATH_MENU_XPOS) && (xtouch <= (CH_MATH_MENU_XPOS + 70))
          &&(ytouch >= CH_MATH_MENU_YPOS) && (ytouch <= CH_MATH_MENU_YPOS + CH_MATH_MENU_HEIGHT))
          //if(mathmenuopen && (xtouch >= settings->menuxpos+380) && (xtouch <= (settings->menuxpos + 500)))// && (!scopesettings.waveviewmode))
        //if(mathmenuopen && (xtouch >= settings->menuxpos) && (xtouch <= settings->menuxpos + 550))// && (!scopesettings.waveviewmode))
      { 
        //Check on A+B button, and in normal view mode
        if((ytouch >= CH_MATH_MENU_YPOS + 6) && (ytouch <= CH_MATH_MENU_YPOS + 46))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //set math mode A + B
          mathmode = 1;
            
          //Show the screen math menu
          scope_channel_math_select(settings);
              
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
          //Check on A-B button, and in normal view mode
        else if((ytouch >= CH_MATH_MENU_YPOS + 52) && (ytouch <= CH_MATH_MENU_YPOS + 92))
        {
          //set math mode A - B
          mathmode = 2;

          //Show the screen math menu
          scope_channel_math_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
        //Check on B-A button, and in normal view mode
        else if((ytouch >= CH_MATH_MENU_YPOS + 98) && (ytouch <= CH_MATH_MENU_YPOS + 138))
        {
          //set math mode A * B
          mathmode = 3;

          //Show the screen math menu
          scope_channel_math_select(settings);
          //scope_channel_open_math_menu(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
        //Check on A*B button, and in normal view mode
        else if((ytouch >= CH_MATH_MENU_YPOS + 144) && (ytouch <= CH_MATH_MENU_YPOS + 184))
        {
          //set math mode A / B
          mathmode = 4;

          //Show the screen math menu
          scope_channel_math_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
        //Check on OFF button, and in normal view mode
        else if((ytouch >= CH_MATH_MENU_YPOS + 190) && (ytouch <= CH_MATH_MENU_YPOS + 230))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //set OFF
          mathmode = 0;

          //Show the screen math menu
          scope_channel_math_select(settings);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
          
          //---------------------------
      }//end else if //else if(mathmenuopen) close_open_channel_menus(settings, 0); //Close any of the sub menus if open (ref menu or math menu)
      
      else if(mathmenuopen && (xtouch >= CH_MATH_MENU_XPOS + 70) && (xtouch <= (CH_MATH_MENU_XPOS + CH_MATH_MENU_WIDTH))
          &&(ytouch >= CH_MATH_MENU_YPOS) && (ytouch <= CH_MATH_MENU_YPOS + CH_MATH_MENU_HEIGHT))
      { 
        //Check on adding button channal A
        if((ytouch >= CH_MATH_MENU_YPOS + 6) && (ytouch <= CH_MATH_MENU_YPOS + 46))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //set Adding channel A
          if (channelA<3)  channelA++; else channelA = 0;
          
          //Show the screen math menu
          scope_channel_math_select(settings);
              
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
        //Check on adding button channal B
        else if((ytouch >= CH_MATH_MENU_YPOS + 52) && (ytouch <= CH_MATH_MENU_YPOS + 92))// && (scopesettings.waveviewmode == 0)) //200 230
        {
          //set Adding channel B
          if (channelB<3)  channelB++; else channelB = 0;
            
          //Show the screen math menu
          scope_channel_math_select(settings);
              
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();   
        }
        /*
        //Check on B-A button, and in normal view mode
        else if((ytouch >= CH_MATH_MENU_YPOS + 98) && (ytouch <= CH_MATH_MENU_YPOS + 138))// && (scopesettings.waveviewmode == 0)) //200 230
        {
        //set math mode B-A
        mathmode = 3;
            
        //Show the screen math menu
        scope_channel_math_select(settings);
        //scope_channel_open_math_menu(settings);
              
        //Wait until touch is released
        tp_i2c_wait_for_touch_release();   
        }
        //Check on A*B button, and in normal view mode
        else if((ytouch >= CH_MATH_MENU_YPOS + 144) && (ytouch <= CH_MATH_MENU_YPOS + 184))// && (scopesettings.waveviewmode == 0)) //200 230
        {
        //set math mode A*B
        mathmode = 4;
            
        //Show the screen math menu
        scope_channel_math_select(settings);
              
        //Wait until touch is released
        tp_i2c_wait_for_touch_release();   
        }
        //Check on OFF button, and in normal view mode
        else if((ytouch >= CH_MATH_MENU_YPOS + 190) && (ytouch <= CH_MATH_MENU_YPOS + 230))// && (scopesettings.waveviewmode == 0)) //200 230
        {
        //set OFF
        mathmode = 0;
            
        //Show the screen math menu
        scope_channel_math_select(settings);
              
        //Wait until touch is released
        tp_i2c_wait_for_touch_release();   
        }
         */ 
          //---------------------------
      } //end else if //else if(mathmenuopen) close_open_channel_menus(settings, 0); //Close any of the sub menus if open (ref menu or math menu)
              
        //*******************************************************************************************
    
        //*******************************************************************************************

        //Wait until touch is released before checking on a new position
        //tp_i2c_wait_for_touch_release();
        
        //Nothing to do here so wait until touch is released
        //tp_i2c_wait_for_touch_release();
    
      //}
        //}
      //}// tu je have touch
      else
      { 
        //Touch outside the menu so wait until touch is released and then quit
        tp_i2c_wait_for_touch_release();
        
        //Close any of the channel menus if open (close all menu -channel menu, ref menu, math menu)
        close_open_channel_menus(settings, 1);

        return;
      }//tu ma  byt have touch
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void handle_acquisition_menu_touch(void)
{
  uint32 i,x,y;

  //Stay in the menu as long as there is no touch outside the menu
  while(1)
  {   
    //Scan the touch panel for touch
    tp_i2c_read_status();
    
    //Check if there is touch
    if(havetouch)
    {
    /*    
    xtouch_tmp=xtouch-ACQ_MENU_XPOS;
    ytouch_tmp=ytouch-ACQ_MENU_YPOS; 
    scope_test_TP();
    */        
      //Check if touch within the menu field
      if((xtouch >= ACQ_MENU_XPOS) && (xtouch <= ACQ_MENU_XPOS + ACQ_MENU_WIDTH) && (ytouch >= ACQ_MENU_YPOS) && (ytouch <= ACQ_MENU_YPOS + ACQ_MENU_HEIGHT))
      {
        //Check on acquisition frequency being set
        if((ytouch >= ACQ_MENU_YPOS + 32) && (ytouch <= ACQ_MENU_YPOS + 149) && (xtouch >= ACQ_MENU_XPOS) && (xtouch <= ACQ_MENU_XPOS + 304))
        {
          //Check if in run state. Changing this setting is only allowed when running or single mode trigger
          if((scopesettings.runstate)||(scopesettings.triggermode == 1))
          {//------------------ acquisition_speed_texts start ------------------
            //Check on the different bounding boxes for the separate settings
            for(i=0;i<((sizeof(acquisition_speed_texts) / sizeof(int8 *))-11);i++)//7
            {
              //Calculate the coordinates for this setting
              x = ((i & 3) * 72) + 10 + ACQ_MENU_XPOS;
              y = ((i >> 2) * 23) + 33 + ACQ_MENU_YPOS;

              //Check if touch within this bounding box
              if((xtouch >= x) && (xtouch <= x + 68) && (ytouch >= y) && (ytouch <= y + 20))
              {
                //Set the new speed
                scopesettings.samplerate = i;

                //Set the FPGA sample rate setting without changing the current time per div setting
                //This way the sampling is actually done with the set speed, but the display stays at the set time per div
                fpga_set_sample_rate(i);

                //Display the new setting
                scope_acquisition_speed_select();

                //Update the viable time per div settings
                scope_acquisition_timeperdiv_select();

                //v1.00v8: Auto / Sin x may now use another drawing mode
                scope_acquisition_trace_select();

                //Update the top menu bar display
                scope_acqusition_settings(0);
                
                //Flag conversion in progres
                //scopesettings.display_data_done = 0;
                break;
              }
            }
          }
        }
        //======================================================================
        //Check on middle button line set
        else if((ytouch >= ACQ_MENU_YPOS + 170) && (ytouch <= ACQ_MENU_YPOS + 210) && (xtouch >= ACQ_MENU_XPOS) && (xtouch <= ACQ_MENU_XPOS + 304))
        {   
          //Check ACQ mode (short or long) button if touch within this bounding box
          //v1.00v5: not in the spectrum and the frequency response views (no roll mode there)
          if((xtouch >= ACQ_MENU_XPOS + 20) && (xtouch <= ACQ_MENU_XPOS + 90) && !spectrum_is_active() && !bode_is_active())
          {
            //Toggle the long_mode state
            //scopesettings.long_mode ^= 1;
            scope_acquisition_ACQ_mode_select();
          }
            
          //v1.00x2: Average and Persist are columns now; the middle button clears both, the right place is free
#if 0
          //Check Average button if touch within this bounding box
          if((xtouch >= ACQ_MENU_XPOS + 120) && (xtouch <= ACQ_MENU_XPOS + 190)&&(!scopesettings.long_mode))
          {
            //Toggle the average_mode state
            //scopesettings.average_mode ^= 1;
            //v1.00w2: step Off / 2 / 4 / 8 / 16
            scopesettings.average_mode = (scopesettings.average_mode + 1) % AVERAGE_MODES;
            scope_acquisition_Average_mode_select();
            scope_acqusition_settings(0);
          }

          //Check Long memory button if touch within this bounding box
          if((xtouch >= ACQ_MENU_XPOS + 220) && (xtouch <= ACQ_MENU_XPOS + 290))
          {
            //Toggle the average_mode state
            //scopesettings.long_memory  ^= 1;
            scopesettings.long_memory  = 0;   //docasne zrusene
            //scope_acquisition_Long_memory_select();
            //v1.00x1: the button is Persist now (Off / 1 s / 3 s / Inf)
            scope_acquisition_persist_touch();
            //Update the top menu bar display
            //scope_acqusition_settings(0);
          }
#endif
          if((xtouch >= ACQ_MENU_XPOS + 106) && (xtouch <= ACQ_MENU_XPOS + 196) && !(spectrum_is_active() && !scopesettings.waveviewmode) && !scope_roll_ui())     //v1.00y5: not in the spectrum view (v1.00z1: nor in the logger roll)
          {
            scope_acquisition_clear_touch();
            tp_i2c_wait_for_touch_release();
            scope_acquisition_clear_button(0);
          }
        }
        //======================================================================
        //Check on time per div being set
        else if((ytouch >= ACQ_MENU_YPOS + 240) && (ytouch <= ACQ_MENU_YPOS + 380) && (xtouch >= ACQ_MENU_XPOS) && (xtouch <= ACQ_MENU_XPOS + 304))
        {
          //Check on the different bounding boxes for the separate settings
          for(i=0;i<((sizeof(time_div_texts) / sizeof(int8 *))-11);i++)//9   
          {
            //Calculate the coordinates for this setting
            x = ((i & 3) * 72) + 10 + ACQ_MENU_XPOS;
            y = ((i >> 2) * 23) + 241 + ACQ_MENU_YPOS;  //191

            //Check if touch within this bounding box
            if((xtouch >= x) && (xtouch <= x + 68) && (ytouch >= y) && (ytouch <= y + 20))
            {
              //Set the new time per div
              scopesettings.timeperdiv = ((sizeof(time_div_texts) / sizeof(int8 *)) - 1) - i;

              //Display the new setting
              scope_acquisition_timeperdiv_select();
              scope_acquisition_trace_select();     //v1.00v8: the mode Auto / Sin x uses now
              scope_acqusition_settings(0);
              break;
            }
          }
        }
        //====================================================================== 
        //Check on memory deep being set
        else if((ytouch >= ACQ_MENU_YPOS + 32) && (ytouch <= ACQ_MENU_YPOS + 210) && (xtouch >= ACQ_MENU_XPOS + 304) && (xtouch <= ACQ_MENU_XPOS + ACQ_MENU_COL3_X))
        {
          //Check on the different bounding boxes for the separate settings
          for(i=0;i<(sizeof(memory_deep_texts) / sizeof(int8 *));i++)
          {
            //Calculate the coordinates for this setting            
            x = 315 + ACQ_MENU_XPOS;
            y = (i * 36) + 33 + ACQ_MENU_YPOS;

            //Check if touch within this bounding box
            if((xtouch >= x) && (xtouch <= x + 54) && (ytouch >= y) && (ytouch <= y + 25))
            {
              //v1.01k1: not in the waveform viewer (the open file keeps its own record length)
              if(scopesettings.waveviewmode)
                break;

              //Set the new memory deep

              //v1.00z4: in the logger roll the roll's own length (MCU RAM, all choices); a new length starts a new record
              if(scope_roll_live())
              {
                scopesettings.rollmemory = acq_memory_choice(i);
                scope_acquisition_memory_deep_select();
                break;
              }

              //v1.00x4: only lengths the FPGA memory holds (the last is 16000 on 0x2050 / AL3 / EP4)
              if(fpga_memory_choice(i) > fpga_max_samples())
                break;

              //extern uint32 a,b,c,d,e,f;
              //scopesettings.samplecount = (i*3000)+3000;  //i= samplecount
              scopesettings.samplecount = fpga_memory_choice(i);
              fpgasettings.totalsamples = scopesettings.samplecount;
              //fpgasettings.totalsamples = (((sizeof(memory_deep_texts) / sizeof(int8 *))*3000));
              //scopesettings.samplecount = (((sizeof(memory_deep_texts) / sizeof(int8 *))*3000));

              //Display the new memory deep
              //scope_acquisition_timeperdiv_select();
              //scope_acqusition_settings(0);
              
              //Calculate trigger position in memory with actual scopesettings.samplecount
              calculate_trigger_position_mem();
              
              scope_acquisition_memory_deep_select();
              //scope_acquisition_trace_select();
              break;
            }
          }
        }
        
        //======================================================================
        //v1.00w5: upper part of the More column (Line width, v1.00w6 persistence)
        //v1.00z1: Persist, Trace (and More) and Clear do nothing in the logger roll (blocked, dimmed); Line works there
        //v1.00z5: Trace works in the logger roll now (Peak / Pro band), only Persist stays blocked
        //else if(scope_roll_ui() &&
        //        (((ytouch >= ACQ_MENU_YPOS + 4) && (ytouch <= ACQ_MENU_YPOS + 210) && (xtouch > ACQ_MENU_XPOS + ACQ_MENU_COL4_X)) ||
        //         ((ytouch >= ACQ_MENU_YPOS + 241) && (xtouch >= ACQ_MENU_XPOS + 304) && (xtouch <= ACQ_MENU_XPOS + ACQ_MENU_COL4_X))))
        else if(scope_roll_ui() &&
                ((ytouch >= ACQ_MENU_YPOS + 4) && (ytouch <= ACQ_MENU_YPOS + 210) && (xtouch > ACQ_MENU_XPOS + ACQ_MENU_COL4_X)))
        {
          tp_i2c_wait_for_touch_release();
        }
        //v1.00y5: Average, Persist, Line, Trace and Clear do nothing in the spectrum view (blocked, dimmed)
        else if(spectrum_is_active() && !scopesettings.waveviewmode &&
                (((ytouch >= ACQ_MENU_YPOS + 4) && (ytouch <= ACQ_MENU_YPOS + 210) && (xtouch > ACQ_MENU_XPOS + ACQ_MENU_COL3_X)) ||
                 ((ytouch >= ACQ_MENU_YPOS + 241) && (xtouch >= ACQ_MENU_XPOS + 304)) ||
                 ((ytouch >= ACQ_MENU_YPOS + 170) && (ytouch <= ACQ_MENU_YPOS + 210) && (xtouch >= ACQ_MENU_XPOS + 106) && (xtouch <= ACQ_MENU_XPOS + 196))))
        {
          tp_i2c_wait_for_touch_release();
        }
        else if((ytouch >= ACQ_MENU_YPOS + 4) && (ytouch <= ACQ_MENU_YPOS + 210) && (xtouch > ACQ_MENU_XPOS + ACQ_MENU_COL3_X) && (xtouch <= ACQ_MENU_XPOS + ACQ_MENU_WIDTH))
        {
          //scope_acquisition_more_touch(xtouch, ytouch);
          //v1.00x2: Average and Persist columns
          scope_acquisition_avg_persist_touch(xtouch, ytouch);
        }
        //v1.00x2: Line in the lower part of the 4th column
        else if((ytouch >= ACQ_MENU_YPOS + 241) && (ytouch <= ACQ_MENU_YPOS + ACQ_MENU_HEIGHT) && (xtouch > ACQ_MENU_XPOS + ACQ_MENU_COL4_X) && (xtouch <= ACQ_MENU_XPOS + ACQ_MENU_WIDTH))
        {
          scope_acquisition_more_touch(xtouch, ytouch);
        }
        //======================================================================
        //Check on trace being set
        else if((ytouch >= ACQ_MENU_YPOS + 241) && (ytouch <= ACQ_MENU_YPOS + ACQ_MENU_HEIGHT) && (xtouch >= ACQ_MENU_XPOS + 304) && (xtouch <= ACQ_MENU_XPOS + ACQ_MENU_WIDTH))
        {
          //Check on the different bounding boxes for the separate settings
          for(i=0;i<TRACE_MODES;i++)  
          {
            //Calculate the coordinates for this setting (v1.00v8: two columns of four)
            x = 315 + ACQ_MENU_XPOS + ((i >> 2) * 76);
            y = ((i & 3) * 36) +  241 + ACQ_MENU_YPOS;//228

            //Check if touch within this bounding box
            if((xtouch >= x) && (xtouch <= x + 54) && (ytouch >= y) && (ytouch <= y + 25))
            {
              //Set the new trace
              scopesettings.ACQ_trace= i;

              //v1.00y2: the hardware peak detect follows the trace mode (FPGA 0x2050)
              //v1.00z5: not in the logger roll (the stream runs, its columns hold the min / max themselves)
              if(scopesettings.runstate && !scope_roll_ui())
                fpga_set_sample_rate(scopesettings.samplerate);

              //Display the new setting
              scope_acquisition_trace_select();
              
              break;
            }
          }
        }
        
        
        //======================================================================     
        
      //------------------------------------------------------------------------

        //Wait until touch is released before checking on a new position
        tp_i2c_wait_for_touch_release();
      }
      else
      {
        //Touch outside the menu so wait until touch is released and then quit
        tp_i2c_wait_for_touch_release();

        return;
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void handle_trigger_menu_touch(void)
{
  //Stay in the menu as long as there is no touch outside the menu
  while(1)
  {
    //Scan the touch panel for touch
    tp_i2c_read_status();

    //Check if there is touch
    if(havetouch)
    {
        
  //xtouch_tmp=xtouch-settings->menuxpos;
  //ytouch_tmp=ytouch-CH_MENU_YPOS;   
  //scope_test_TP();
  
  
      //Check if touch within the menu field
      if((xtouch >= TRIGGER_MENU_XPOS) && (xtouch <= TRIGGER_MENU_XPOS+TRIGGER_MENU_WIDTH) && (ytouch >= TRIGGER_MENU_YPOS) && (ytouch <= TRIGGER_MENU_YPOS+TRIGGER_MENU_HEIGHT)) //232
      {
        //Check on trigger mode, and not in waveform view
        //if((ytouch >= TRIGGER_MENU_YPOS+5) && (ytouch <= TRIGGER_MENU_YPOS+29) && (!scopesettings.waveviewmode))
        if((ytouch >= TRIGGER_MENU_YPOS+5) && (ytouch <= TRIGGER_MENU_YPOS+52) && (!scopesettings.waveviewmode))
        {
          //Check on auto
          if((xtouch >= TRIGGER_MENU_XPOS+116) && (xtouch <= TRIGGER_MENU_XPOS+152))//112-148
          { 
            //Set to auto mode
            set_trigger_mode(0);
            
            // clear view area
            scope_clear_wavescreen(); 
            
            tp_i2c_wait_for_touch_release();
          }
        //}
        //Check on trigger mode, and not in waveform view
        //if((ytouch >= TRIGGER_MENU_YPOS+28) && (ytouch <= TRIGGER_MENU_YPOS+52) && (!scopesettings.waveviewmode))
        //{
          //Check on single
          else if((xtouch >= TRIGGER_MENU_XPOS+65) && (xtouch <= TRIGGER_MENU_XPOS+112))//67-114
          {
            //Set to single mode
            set_trigger_mode(1);
            
            // clear view area
            scope_clear_wavescreen(); 
            
            tp_i2c_wait_for_touch_release();
          }
          //Check on normal
          else if((xtouch >= TRIGGER_MENU_XPOS+156) && (xtouch <= TRIGGER_MENU_XPOS+210))//146-200
          {
            //Set to normal mode
            set_trigger_mode(2);
            
            // clear view area
            scope_clear_wavescreen(); 
            
            tp_i2c_wait_for_touch_release();
          }
        }
        //Check on trigger edge, and not in waveform view
        else if((ytouch >= TRIGGER_MENU_YPOS+61) && (ytouch <= TRIGGER_MENU_YPOS+107) && (!scopesettings.waveviewmode)) //120 155 ,125-147
        {
          //Check on rising
          if((xtouch >= TRIGGER_MENU_XPOS+70) && (xtouch <= TRIGGER_MENU_XPOS+125))    //626-666
          {
            //Set the trigger edge to rising
            scopesettings.triggeredge = 0;

            //Update the FPGA
            fpga_set_trigger_edge();

            //Display this
            scope_trigger_edge_select();
            scope_trigger_settings(0);
            
            // clear view area
            scope_clear_wavescreen(); 
            
            tp_i2c_wait_for_touch_release();
          }
          //Check on falling
          else if((xtouch >= TRIGGER_MENU_XPOS+150) && (xtouch <= TRIGGER_MENU_XPOS+205))   //671-716
          {
            //Set the trigger edge to falling
            scopesettings.triggeredge = 1;

            //Update the FPGA
            fpga_set_trigger_edge();

            //Display this
            scope_trigger_edge_select();
            scope_trigger_settings(0);
            
            // clear view area
            scope_clear_wavescreen(); 
            
            tp_i2c_wait_for_touch_release();
          }
        }
        //Check on trigger channel, and not in waveform view
        else if((ytouch >= TRIGGER_MENU_YPOS+117) && (ytouch <= TRIGGER_MENU_YPOS+163) && (!scopesettings.waveviewmode)) //185 220 ,188-210
        {
          //Check on channel 1
          if((xtouch >= TRIGGER_MENU_XPOS+70) && (xtouch <= TRIGGER_MENU_XPOS+103))
          {
            //Only when the channel is enabled
            if(scopesettings.channel1.enable)
            {
              //Set the channel 1 as trigger source
              scopesettings.triggerchannel = 0;

              //Update the FPGA
              fpga_set_trigger_channel();
              
              //Set the trigger vertical position to match channel 1 trace position
              scope_calculate_trigger_vertical_position();

              //Display this
              scope_trigger_channel_select();
              scope_trigger_settings(0);
              
              // clear view area
              scope_clear_wavescreen(); 
              
              tp_i2c_wait_for_touch_release();
            }
          }
          //Check on channel 2
          else if((xtouch >= TRIGGER_MENU_XPOS+121) && (xtouch <= TRIGGER_MENU_XPOS+154))
          {
            //Only when the channel is enabled
            if(scopesettings.channel2.enable)
            {
              //Set channel 2 as trigger source
              scopesettings.triggerchannel = 1;

              //Update the FPGA
              fpga_set_trigger_channel();

              //Set the trigger vertical position to match channel 2 trace position
              scope_calculate_trigger_vertical_position();

              //Display this
              scope_trigger_channel_select();
              scope_trigger_settings(0);
              
              // clear view area
              scope_clear_wavescreen(); 
              
              tp_i2c_wait_for_touch_release();
            }
          }//Check on external input
          //v1.00z1: no EXT in the logger roll (the stream has CH1 / CH2 only)
          //v1.01i0: EXT in the roll with FPGA 0x2050 / 0x3050 (the pin is read with the columns, test.c rollf_ext_fired)
#if 0
          else if((xtouch >= TRIGGER_MENU_XPOS+172) && (xtouch <= TRIGGER_MENU_XPOS+205) && !scope_roll_ui())
#endif
          else if((xtouch >= TRIGGER_MENU_XPOS+172) && (xtouch <= TRIGGER_MENU_XPOS+205) && (!scope_roll_ui() || FPGA_IS_153F_PORT()))
          {
            //Only when the channel is enabled
            //if(scopesettings.channel2.enable)
            //{
              //Set Ext. input as trigger source
              scopesettings.triggerchannel = 2;

              //Update the FPGA
              //fpga_set_trigger_channel();
              //v1.00z7: 0x2050 / 0x3050 has the EXT trigger on the calibration pin
              if(FPGA_IS_153F_PORT())
                fpga_set_trigger_channel();

              //Set the trigger vertical position to match channel 2 trace position
              //scope_calculate_trigger_vertical_position();

              //Display this
              scope_trigger_channel_select();
              scope_trigger_settings(0);
              
              // clear view area
              scope_clear_wavescreen();
              
              tp_i2c_wait_for_touch_release();
            //}
          }
        }
        //Check on tigger position (Always50%), and not in waveform view
        //v1.00z1: no trigger position in the logger roll
        else if((ytouch >= TRIGGER_MENU_YPOS+173) && (ytouch <= TRIGGER_MENU_YPOS+219) && (!scopesettings.waveviewmode) && !scope_roll_ui()) //125-147
        {
          //Check on tigger position 25%
          if((xtouch >= TRIGGER_MENU_XPOS+70) && (xtouch <= TRIGGER_MENU_XPOS+103))
          {       
            //Set trigger position in memory
            scopesettings.trigger_position_mem = 1;
            
            //Calculate trigger position in memory
            calculate_trigger_position_mem();
            
            //Display this
            scope_trigger_position_select();
              
            tp_i2c_wait_for_touch_release();
          }
          //Check on tigger position 50%
          else if((xtouch >= TRIGGER_MENU_XPOS+121) && (xtouch <= TRIGGER_MENU_XPOS+154))
          {         

            
            //Set trigger position in memory
            scopesettings.trigger_position_mem = 2;
            
            //Calculate trigger position in memory
            calculate_trigger_position_mem();

            //Display this
            scope_trigger_position_select();
              
            tp_i2c_wait_for_touch_release();
          }
          //Check on tigger position 75%
          else if((xtouch >= TRIGGER_MENU_XPOS+172) && (xtouch <= TRIGGER_MENU_XPOS+205))
          {
            //Set trigger position in memory
            scopesettings.trigger_position_mem = 3;
            
            //Calculate trigger position in memory
            calculate_trigger_position_mem();
            
            //Display this
            scope_trigger_position_select();
              
            tp_i2c_wait_for_touch_release();
          }
        }
        //Check on HoldOff, and not in waveform view
        else if((ytouch >= TRIGGER_MENU_YPOS+229) && (ytouch <= TRIGGER_MENU_YPOS+275) && (!scopesettings.waveviewmode)) //125-147
        {
          //Check on box with hold off value
          //v1.00x3: only with FPGA 0x2050 (hold-off 0x1B), the box is x 70 .. 162 now
          //if((xtouch >= TRIGGER_MENU_XPOS+80) && (xtouch <= TRIGGER_MENU_XPOS+130))
          //v1.00z1: nor in the logger roll (the FPGA trigger is not used there)
          if(!FPGA_IS_153F_PORT() || scope_roll_ui())
          {
            tp_i2c_wait_for_touch_release();
          }
          else if((xtouch >= TRIGGER_MENU_XPOS+70) && (xtouch <= TRIGGER_MENU_XPOS+162))
          {
            //Check if already open
            if(holdoffmenuopen == 0)//refnenu
            {
              //Close any of the sub menus if open
              close_open_trigger_menus(0); //close_open_channel_menus(settings, 0);
              
              //Set this item active
              //scope_channel_ref_menu_item(settings, 1);
              
              //Wait until touch is released
              tp_i2c_wait_for_touch_release();
              
              //Save the screen under the menu
              display_set_destination_buffer(displaybuffer2);
              display_copy_rect_from_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT); //key (hold off) menu
            
              //Signal the hold off menu is opened
              holdoffmenuopen = 1; 
              
              //buffer_set_number(fpgasettings.value_holdoff_trigger);
              //v1.00x3: start with the current value (ms)
              //buffer_set_number(fpgasettings.en_holdoff_trigger ? fpgasettings.value_holdoff_trigger : 0);
              //v1.00x5: in its unit (ms / us / ns), 5 ns steps
              holdoff_ticks_to_buffer(fpgasettings.en_holdoff_trigger ? fpgasettings.holdoff_ticks : 0);

              //Show the screen key (hold off) menu
              scope_open_keyboard_menu();//scope_channel_open_ref_menu(settings);
              holdoff_show_unit();     //v1.00x5

              //Touch outside the menu so wait until touch is released and then quit
        //tp_i2c_wait_for_touch_release();


            }

            handle_keyboard_menu_touch();
            //Touch outside the menu so wait until touch is released and then quit
       // tp_i2c_wait_for_touch_release();

            //v1.00x5: the entered value in 5 ns clocks (0 = off) to the FPGA
            {
              uint32 t = holdoff_buffer_to_ticks();

              if(t)
                fpgasettings.holdoff_ticks = t;

              fpgasettings.en_holdoff_trigger = (t > 0);
              fpga_set_holdoff();
              scope_hold_off_select();
            }

            //v1.00x3: the entered value in ms (0 = off, at most 21000 ms) to the FPGA
#if 0
            {
              int32 v = buffer_to_int32();

              if(v < 0)
                v = 0;
              else if(v > 21000)
                v = 21000;

              fpgasettings.value_holdoff_trigger = (uint16)v;
              fpgasettings.en_holdoff_trigger    = (v > 0);
              fpga_set_holdoff();
              scope_hold_off_select();
            }
#endif

          }
          //********************************************************************
          //Check on 0 ms button
          //else if((xtouch >= TRIGGER_MENU_XPOS+175) && (xtouch <= TRIGGER_MENU_XPOS+205))
          //v1.00x3: Off button (x 170 .. 205): hold-off off, the value is kept for the next time
          else if((xtouch >= TRIGGER_MENU_XPOS+170) && (xtouch <= TRIGGER_MENU_XPOS+205))
          {
            //fpgasettings.en_holdoff_trigger = 0;
            //v1.00x7: ON / OFF toggle, the value stays (ON without a value starts with 1 ms)
            if(!fpgasettings.en_holdoff_trigger && !fpgasettings.holdoff_ticks)
              fpgasettings.holdoff_ticks = 200000;

            fpgasettings.en_holdoff_trigger = !fpgasettings.en_holdoff_trigger;
            fpga_set_holdoff();
            scope_hold_off_select();
            tp_i2c_wait_for_touch_release();
          }
        }
        //Check on 50% button and not in waveform view
        else if((ytouch >= TRIGGER_MENU_YPOS+284) && (ytouch <= TRIGGER_MENU_YPOS+332) && (!scopesettings.waveviewmode)) //125-147
        {
          //Toggle the always trigger 50% state
          scopesettings.alwaystrigger50 ^= 1;
          
          //Show the state 
          scope_display_slide_button(TRIGGER_MENU_XPOS + 140, TRIGGER_MENU_YPOS + 296, scopesettings.alwaystrigger50, GREEN_COLOR);//298
        }
        //else if(holdoffmenuopen)close_open_trigger_menus(0);
        //Wait until touch is released before checking on a new position

       // tp_i2c_wait_for_touch_release(); // doplnit do ostatnych tlacidiel aby nebliakli
      }
      else
      {         
        //Touch outside the menu so wait until touch is released and then quit
        tp_i2c_wait_for_touch_release();
        
        //Close any of the trigger menus if open (close all menu -hold off menu....)
        close_open_trigger_menus(1);

        return;
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void handle_generator_menu_touch(void)
{
  //v1.01f9: source row and only the rows of the source (generator.c)
  gen_menu_touch_loop();
}

#if 0 //v1.01f9: fixed 7 rows, replaced by gen_menu_touch_loop
void handle_generator_menu_touch_old(void)
{
  //Stay in the menu as long as there is no touch outside the menu
  while(1)
  {
    int32 tmp;
    //Scan the touch panel for touch
    tp_i2c_read_status();

    //Check if there is touch
    if(havetouch)
    {
     
      if(dev_mode)
      {
        xtouch_tmp=xtouch-GEN_MENU_XPOS;
        ytouch_tmp=ytouch-GEN_MENU_YPOS;   
        scope_test_TP();
      }
  
  
      //Check if touch within the menu field
      if((xtouch >= GEN_MENU_XPOS) && (xtouch <= GEN_MENU_XPOS+GEN_MENU_WIDTH) && (ytouch >= GEN_MENU_YPOS) && (ytouch <= GEN_MENU_YPOS+GEN_MENU_HEIGHT)) //232
      {
        //====================================================================================================
        //Check on buttons on power flor 1
        if((ytouch >= GEN_MENU_YPOS+4) && (ytouch <= GEN_MENU_YPOS+52) && (!scopesettings.waveviewmode))
        {
          //Toggle the on/off state
          fpgasettings.gen_enable ^= 1;
          
          //Update the FPGA
          fpga_on_off_generator();
          
          //Show the state (generator on or off)
          scope_display_slide_button(TRIGGER_MENU_XPOS + 162, TRIGGER_MENU_YPOS + 17, fpgasettings.gen_enable, GREEN_COLOR);
          
          //Wait until touch is released before checking on a new position
          tp_i2c_wait_for_touch_release();
          
          //Set the button inactive
          scope_generator_settings(0);
        
          //********************************************************************
          //Check on DSO gen
          if((xtouch >= GEN_MENU_XPOS+65) && (xtouch <= GEN_MENU_XPOS+112))//67-114
          { 

          }
          //********************************************************************
          //Check on Extern gen
          else if((xtouch >= GEN_MENU_XPOS+116) && (xtouch <= GEN_MENU_XPOS+152))//112-148 
          {

          }
          //********************************************************************
          //Check on Configuration extern gen
          else if((xtouch >= GEN_MENU_XPOS+156) && (xtouch <= GEN_MENU_XPOS+210))//146-200
          {

          }
        }
        //====================================================================================================
        //Check on buttons on wave flor 2
        else if((ytouch >= GEN_MENU_YPOS+60) && (ytouch <= GEN_MENU_YPOS+108) && (!scopesettings.waveviewmode)) //120 155 ,125-147
        {
          //Check on square
          if((xtouch >= GEN_MENU_XPOS+65) && (xtouch <= GEN_MENU_XPOS+112))//67-114
          { 
            fpgasettings.gen_wave_select = 0; //0-square, 1-sine, 2-triangle
          }
          //********************************************************************
          //Check on sine
          else if((xtouch >= GEN_MENU_XPOS+116) && (xtouch <= GEN_MENU_XPOS+152))//112-148 
          {
            fpgasettings.gen_wave_select = 1;
          }
          //********************************************************************
          //Check on triangle
          else if((xtouch >= GEN_MENU_XPOS+156) && (xtouch <= GEN_MENU_XPOS+210))//146-200
          {
            fpgasettings.gen_wave_select = 2;
          }
          
          gen_wave_select();
          
          //Wait until touch is released
          tp_i2c_wait_for_touch_release(); 
          
          //Set the button inactive
          scope_generator_settings(0);
        }
        //====================================================================================================
        //Check on buttons on freq flor 3
        else if((ytouch >= GEN_MENU_YPOS+116) && (ytouch <= GEN_MENU_YPOS+164) && (!scopesettings.waveviewmode)) //185 220 ,188-210
        {
          //Check on box with frequency value
          if((xtouch >= GEN_MENU_XPOS+80) && (xtouch <= GEN_MENU_XPOS+150))
          {
            //Check if already open
            if(freqmenuopen == 0)//refnenu
            {
              //Close any of the sub menus if open
              close_open_gen_menus(0); //close_open_channel_menus(settings, 0);
              
              //Set this item active
              //scope_channel_ref_menu_item(settings, 1);
              
              //Wait until touch is released
              tp_i2c_wait_for_touch_release();
              
              //Save the screen under the menu
              display_set_destination_buffer(displaybuffer2);
              display_copy_rect_from_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT); //key (hold off) menu
            
              //Signal the frequency menu is opened
              freqmenuopen = 1;
              
              buffer_set_number(fpgasettings.gen_freq);
              
              //Show the screen key (frequency) menu
              scope_open_keyboard_menu();//scope_channel_open_ref_menu(settings);
              
                       
            } 
            
            handle_keyboard_menu_touch(); 
 
             tmp = buffer_to_int32();
            if (tmp > GEN_f_MAX)fpgasettings.gen_freq = GEN_f_MAX;
              else if (tmp < 0)fpgasettings.gen_freq = 0; 
                else fpgasettings.gen_freq = tmp;
            
            fpga_set_generator_freq(fpgasettings.gen_freq);
            
            gen_freq_select();
            
            //Set the button inactive
            scope_generator_settings(0);
          

          }
          //********************************************************************
          //Check on 1 kHz button
          else if((xtouch >= GEN_MENU_XPOS+175) && (xtouch <= GEN_MENU_XPOS+205)) //else if((xtouch >= GEN_MENU_XPOS+172) && (xtouch <= GEN_MENU_XPOS+205))
          {   
            //Select the font for the texts
            display_set_font(&font_3);
            //Display the green text and frame
            display_set_fg_color(GREEN_COLOR);
            display_draw_rounded_rect(GEN_MENU_XPOS+165, GEN_MENU_YPOS+129, 42, 22, 2);
            display_text(GEN_MENU_XPOS+169, GEN_MENU_YPOS+132,  "1 kHz");//695 155 33
    
            fpgasettings.gen_freq = 1000; //1000Hz freq
            fpga_set_generator_freq(fpgasettings.gen_freq);
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release(); 
            
            gen_freq_select();
            
            //Set the button inactive
            scope_generator_settings(0);
          }
        }
        //====================================================================================================
        //Check on buttons on duty flor 4
        else if((ytouch >= GEN_MENU_YPOS+172) && (ytouch <= GEN_MENU_YPOS+220) && (!scopesettings.waveviewmode)) //125-147
        {
          //Check on box with duty value 
          if((xtouch >= GEN_MENU_XPOS+90) && (xtouch <= GEN_MENU_XPOS+140))
          {
            //Check if already open
            if(dutymenuopen == 0)//refnenu
            {
              //Close any of the sub menus if open
              close_open_gen_menus(0); //close_open_channel_menus(settings, 0);
              
              //Set this item active
              //scope_channel_ref_menu_item(settings, 1);
              
              //Wait until touch is released
              tp_i2c_wait_for_touch_release();
              
              //Save the screen under the menu
              display_set_destination_buffer(displaybuffer2);
              display_copy_rect_from_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT); //key (hold off) menu
            
              //Signal the hold off menu is opened
              dutymenuopen = 1;
              
              buffer_set_number(fpgasettings.gen_duty);
              
              //Show the screen key (duty) menu
              scope_open_keyboard_menu();//scope_channel_open_ref_menu(settings);
                       
            } 
            handle_keyboard_menu_touch(); 
            
            tmp = buffer_to_int32(); 
            if (tmp > 100)fpgasettings.gen_duty = 100; 
              else if (tmp < 0)fpgasettings.gen_duty = 0; 
                else fpgasettings.gen_duty = tmp;
            fpga_set_generator_duty(fpgasettings.gen_duty);
            
            gen_duty_select();
            
            //Set the button inactive
            scope_generator_settings(0);
          }
          //********************************************************************
          //Check on 50% duty button
          else if((xtouch >= GEN_MENU_XPOS+175) && (xtouch <= GEN_MENU_XPOS+205)) //else if((xtouch >= GEN_MENU_XPOS+172) && (xtouch <= GEN_MENU_XPOS+205))
          {
            //Select the font for the texts
            display_set_font(&font_3);
            //Display the yellow text and frame
            display_set_fg_color(YELLOW_COLOR);
            display_draw_rounded_rect(GEN_MENU_XPOS+165, GEN_MENU_YPOS+185, 42, 22, 2);
            display_text(GEN_MENU_XPOS+175, GEN_MENU_YPOS+188, "50%");//175

            fpgasettings.gen_duty = 50; //50% duty
            fpga_set_generator_duty(fpgasettings.gen_duty);
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release(); 
            
            gen_duty_select();
            
            //Set the button inactive
            scope_generator_settings(0);
          }
        }
        //====================================================================================================
        //Check on buttons on ampl flor 5
        else if((ytouch >= GEN_MENU_YPOS+228) && (ytouch <= GEN_MENU_YPOS+276) && (!scopesettings.waveviewmode)) //125-147
        {
          //Check on box with amplitude value
          if((xtouch >= GEN_MENU_XPOS+80) && (xtouch <= GEN_MENU_XPOS+150))
          {
            //Check if already open
            if(amplmenuopen == 0)//refnenu
            {
              //Close any of the sub menus if open
              close_open_gen_menus(0); //close_open_channel_menus(settings, 0);
              
              //Set this item active
              //scope_channel_ref_menu_item(settings, 1);
              
              //Wait until touch is released
              tp_i2c_wait_for_touch_release();
              
              //Save the screen under the menu
              display_set_destination_buffer(displaybuffer2);
              display_copy_rect_from_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT); //key (hold off) menu
            
              //Signal the amplitude menu is opened
              amplmenuopen = 1; 
              
              buffer_set_number(fpgasettings.gen_ampl);
              
              //Show the screen key (amplitude) menu
              scope_open_keyboard_menu();//scope_channel_open_ref_menu(settings);
              
                      
            } 
            handle_keyboard_menu_touch(); 
            
            fpgasettings.gen_ampl = buffer_to_int32(); 
            //fpga_set_generator_ampl(fpgasettings.gen_ampl);
            
          }
          //********************************************************************
          //Check on 5.00V button
          else if((xtouch >= GEN_MENU_XPOS+175) && (xtouch <= GEN_MENU_XPOS+205)) //else if((xtouch >= GEN_MENU_XPOS+172) && (xtouch <= GEN_MENU_XPOS+205))
          {
//Wait until touch is released before checking on a new position
        tp_i2c_wait_for_touch_release();
          }
        }
        //====================================================================================================
        //Check on buttons on offset flor 6
        else if((ytouch >= GEN_MENU_YPOS+284) && (ytouch <= GEN_MENU_YPOS+332) && (!scopesettings.waveviewmode)) //125-147
        {
          //Check on box with offset value
          if((xtouch >= GEN_MENU_XPOS+80) && (xtouch <= GEN_MENU_XPOS+150))
          {
            //Check if already open
            if(offsetmenuopen == 0)//refnenu
            {
              //Close any of the sub menus if open
              close_open_gen_menus(0); //close_open_channel_menus(settings, 0);
              
              //Set this item active
              //scope_channel_ref_menu_item(settings, 1);
              
              //Wait until touch is released
              tp_i2c_wait_for_touch_release();
              
              //Save the screen under the menu
              display_set_destination_buffer(displaybuffer2);
              display_copy_rect_from_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT); //key (offset) menu
            
              //Signal the offset menu is opened
              offsetmenuopen = 1;
              
              buffer_set_number(fpgasettings.gen_offset);
              
              //Show the screen key (offset) menu
              scope_open_keyboard_menu();
                       
            } 
            handle_keyboard_menu_touch(); 
            
            fpgasettings.gen_offset = buffer_to_int32(); 
            //fpga_set_generator_offset(fpgasettings.gen_offset);
          
          }
          //********************************************************************
          //Check on 2.50V button
          else if((xtouch >= GEN_MENU_XPOS+175) && (xtouch <= GEN_MENU_XPOS+205)) //else if((xtouch >= GEN_MENU_XPOS+172) && (xtouch <= GEN_MENU_XPOS+205))
          {
        //Wait until touch is released before checking on a new position
        tp_i2c_wait_for_touch_release();
          }
        }
        //====================================================================================================
        //Check on buttons on phase flor 7
        else if((ytouch >= GEN_MENU_YPOS+340) && (ytouch <= GEN_MENU_YPOS+388) && (!scopesettings.waveviewmode)) //125-147
        {
          //Check on 
          if((xtouch >= GEN_MENU_XPOS+80) && (xtouch <= GEN_MENU_XPOS+150))
          {
          //Check if already open
            if(phasemenuopen == 0)//refnenu
            {
              //Close any of the sub menus if open
              close_open_gen_menus(0); //close_open_channel_menus(settings, 0);
              
              //Set this item active
              //scope_channel_ref_menu_item(settings, 1);
              
              //Wait until touch is released
              tp_i2c_wait_for_touch_release();
              
              //Save the screen under the menu
              display_set_destination_buffer(displaybuffer2);
              display_copy_rect_from_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT); //key (offset) menu
            
              //Signal the phase menu is opened
              phasemenuopen = 1;
              
              buffer_set_number(fpgasettings.gen_phase);
              
              //Show the screen key (phase) menu
              scope_open_keyboard_menu();
                       
            } 
            handle_keyboard_menu_touch();
            
            fpgasettings.gen_phase = buffer_to_int32(); 
            //fpga_set_generator_phase(fpgasettings.gen_phase);
            

          }
          //********************************************************************
          //Check on phase 0 button
          else if((xtouch >= GEN_MENU_XPOS+175) && (xtouch <= GEN_MENU_XPOS+205)) //else if((xtouch >= GEN_MENU_XPOS+172) && (xtouch <= GEN_MENU_XPOS+205))
          {

            //Wait until touch is released before checking on a new position
        tp_i2c_wait_for_touch_release();
          }
        }
        //else if(freqmenuopen || dutymenuopen || amplmenuopen || offsetmenuopen || phasemenuopen)close_open_gen_menus(0);
        //====================================================================================================
        //Wait until touch is released before checking on a new position
        //tp_i2c_wait_for_touch_release(); // doplnik pre kr=azdy prikaz zvlast
      }
      else
      {  
        //Touch outside the menu so wait until touch is released and then quit
        tp_i2c_wait_for_touch_release();
        
        //Close any of the generator menus if open (close all menu -freq menu, duty menu, ampl menu, offset menu, phase menu)
        close_open_gen_menus(1);

        return;
      }
    }
  }
}
#endif

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------

//v1.00x5: hold-off entry on the keyboard: a number with an optional decimal comma and the unit chosen with the m / u /
//n keys (ms default). The FPGA takes 5 ns clocks, 5 ns .. 21.47 s.
uint8 holdoff_unit = HOLDOFF_UNIT_MS;

void holdoff_add_comma(void)
{
  extern char  numbuffer[NUMBUF_MAX];
  extern uint8 numbuffer_len;
  extern uint8 numchange;
  uint32 i;

  //A new entry starts with "0,"
  if(numchange)
  {
    buffer_add_digit('0');
  }

  for(i = 0; i < numbuffer_len; i++)
    if(numbuffer[i] == ',')
      return;

#if 0 //v1.01g9: buffer_add_digit takes digits only, the comma was never written
  buffer_add_digit(',');
#endif
  buffer_add_comma();
}

//v1.00x6: no unit text any more (the unit keys show it, the chosen one green); old text below
void holdoff_show_unit(void)
{
}

void holdoff_show_unit_old(void)
{
  static const char *names[3] = { "Unit: ms", "Unit: us", "Unit: ns" };

  display_set_font(&font_3);
  display_set_fg_color(GREY_COLOR);
  display_fill_rect(KEY_MENU_XPOS + 20, KEY_MENU_YPOS + 32, 110, 27);
  display_set_fg_color(YELLOW_COLOR);
  display_text(KEY_MENU_XPOS + 26, KEY_MENU_YPOS + 38, (int8 *)names[(holdoff_unit < 3) ? holdoff_unit : 0]);
}

//The entry in 5 ns clocks (rounded, a value above 0 gives at least one clock, at most 0xFFFFFFFF = 21.47 s)
uint32 holdoff_buffer_to_ticks(void)
{
  extern char  numbuffer[NUMBUF_MAX];
  extern uint8 numbuffer_len;
  uint64 m = 0, div = 1, t;
  uint32 i, frac = 0;

  for(i = 0; i < numbuffer_len; i++)
  {
    char c = numbuffer[i];

    if(c == ',')
      frac = 1;
    else if((c >= '0') && (c <= '9') && (m < 100000000000ull))
    {
      m = (m * 10) + (c - '0');

      if(frac)
        div *= 10;
    }
  }

  if(m == 0)
    return(0);

  //clocks = value * (s: 200000000, ms: 200000, us: 200, ns: 1/5)
  if(holdoff_unit == HOLDOFF_UNIT_S)
    t = ((m * 200000000) + (div / 2)) / div;
  else if(holdoff_unit == HOLDOFF_UNIT_MS)
    t = ((m * 200000) + (div / 2)) / div;
  else if(holdoff_unit == HOLDOFF_UNIT_US)
    t = ((m * 200) + (div / 2)) / div;
  else
    t = (m + ((div * 5) / 2)) / (div * 5);

  if(t == 0)
    t = 1;

  //if(t > 0xFFFFFFFFull)
  //  t = 0xFFFFFFFFull;
  //v1.00x8: at most 21 s (4 200 000 000 clocks of 5 ns)
  if(t > 4200000000ull)
    t = 4200000000ull;

  return((uint32)t);
}

//The keyboard starts with the current value in the biggest unit that shows it as a whole number
void holdoff_ticks_to_buffer(uint32 ticks)
{
  //v1.00x6: whole seconds in s
  if(ticks && ((ticks % 200000000) == 0))
  {
    holdoff_unit = HOLDOFF_UNIT_S;
    buffer_set_number(ticks / 200000000);
  }
  else if((ticks % 200000) == 0)
  {
    holdoff_unit = HOLDOFF_UNIT_MS;
    buffer_set_number(ticks / 200000);
  }
  else if((ticks % 200) == 0)
  {
    holdoff_unit = HOLDOFF_UNIT_US;
    buffer_set_number(ticks / 200);
  }
  else
  {
    holdoff_unit = HOLDOFF_UNIT_NS;
    buffer_set_number((ticks > 400000000) ? 2000000000 : (int32)(ticks * 5));
  }
}

void handle_keyboard_menu_touch(void)
{
  uint32 x,y,z;
  uint8 number_len = 0;
  extern char numbuffer[NUMBUF_MAX];
  extern uint8 numbuffer_len;
  extern uint8 numchange;
  
  numchange = 1;

  //Stay in the menu as long as there is no touch outside the menu
  while(1)
  {   
    //Scan the touch panel for touch
    tp_i2c_read_status();
    
    //Check if there is touch
    if(havetouch)
    {/*
      if(dev_mode)
      {
        xtouch_tmp=xtouch-KEY_MENU_XPOS;
        ytouch_tmp=ytouch-KEY_MENU_YPOS; 
        scope_test_TP();
      }
       */     
      //Check if touch within the menu field
      if((xtouch >= KEY_MENU_XPOS) && (xtouch <= KEY_MENU_XPOS + KEY_MENU_WIDTH) && (ytouch >= KEY_MENU_YPOS) && (ytouch <= KEY_MENU_YPOS + KEY_MENU_HEIGHT))
      {
        //Check on time per div being set
        if((ytouch >= KEY_MENU_YPOS + 80) && (ytouch <= KEY_MENU_YPOS + 280))//80-350
        {
          x = KEY_MENU_XPOS;
          y = KEY_MENU_YPOS;
          z='0';

          //v1.01g9: external generator: keys not used for this value do nothing; comma, +/-, mV, V of the volt entry
          if(gen_kb_mode)
          {
            int32 col = -1, row = -1;
            int32 rx = (int32)xtouch - (int32)x, ry = (int32)ytouch - (int32)y;

            if((rx >= 15) && (rx <= 55))        col = 0;
            else if((rx >= 70) && (rx <= 110))  col = 1;
            else if((rx >= 130) && (rx <= 170)) col = 2;
            else if((rx >= 190) && (rx <= 230)) col = 3;
            else if((rx >= 245) && (rx <= 285)) col = 4;

            if((ry >= 80) && (ry <= 120))       row = 0;
            else if((ry >= 130) && (ry <= 170)) row = 1;
            else if((ry >= 180) && (ry <= 220)) row = 2;
            else if((ry >= 235) && (ry <= 275)) row = 3;

            if((col < 0) || (row < 0) || !gen_kb_key_ok((row * 5) + col))
            {
              tp_i2c_wait_for_touch_release();
              continue;
            }

            if(gen_kb_special((row * 5) + col))
              goto gen_kb_number;
          }
          
          //Check if touch within this bounding box
          if((ytouch >= y + 80) && (ytouch <= y + 120))//riadok 1 100
          {     
            if((xtouch >= x + 15) &&  (xtouch <= x + 55))   buffer_add_digit('7');//z='7';    //1 cislo z lava 40 35
            if((xtouch >= x + 70) &&  (xtouch <= x + 110))  buffer_add_digit('8');//z='8';    //2 cislo z lava 90  90
            if((xtouch >= x + 130) && (xtouch <= x + 170))  buffer_add_digit('9');//z='9';    //3 cislo z lava 150
            if((xtouch >= x + 190) && (xtouch <= x + 230))  z='m';    //4 cislo z lava 210
            if((xtouch >= x + 245) && (xtouch <= x + 285) && !holdoffmenuopen)  {buffer_add_digit('0');buffer_add_digit('0');buffer_add_digit('0');}//z='k';    //4 cislo z lava 260 265   v1.00x6: not for the hold-off
          } 
                    //Check if touch within this bounding box
          else if((ytouch >= y + 130) && (ytouch <= y + 170))//riadok 2 150
          {                
            if((xtouch >= x + 15) &&  (xtouch <= x + 55))   buffer_add_digit('4');//z='4';    //1 cislo z lava 40
            if((xtouch >= x + 70) &&  (xtouch <= x + 110))  buffer_add_digit('5');//z='5';    //2 cislo z lava 90
            if((xtouch >= x + 130) && (xtouch <= x + 170))  buffer_add_digit('6');//z='6';    //3 cislo z lava 150
            if((xtouch >= x + 190) && (xtouch <= x + 230))  z='u';    //4 cislo z lava 210
            if((xtouch >= x + 245) && (xtouch <= x + 285) && !holdoffmenuopen)  {buffer_add_digit('0');buffer_add_digit('0');buffer_add_digit('0');
                                                             buffer_add_digit('0');buffer_add_digit('0');buffer_add_digit('0');}//z='M';    //4 cislo z lava 260   v1.00x6: not for the hold-off
          }
          else if((ytouch >= y + 180) && (ytouch <= y + 220))//riadok 3 200
          {
            if((xtouch >= x + 15) &&  (xtouch <= x + 55))   buffer_add_digit('1');//z='1';    //1 cislo z lava 40
            if((xtouch >= x + 70) &&  (xtouch <= x + 110))  buffer_add_digit('2');//z='2';    //2 cislo z lava 90
            if((xtouch >= x + 130) && (xtouch <= x + 170))  buffer_add_digit('3');//z='3';    //3 cislo z lava 150
            if((xtouch >= x + 190) && (xtouch <= x + 230))  z='n';    //4 cislo z lava 210
            if((xtouch >= x + 245) && (xtouch <= x + 285))  z='G';    //4 cislo z lava 260
          }
          else if((ytouch >= y + 235) && (ytouch <= y + 275))//riadok 4 255
          {
            if((xtouch >= x + 15) &&  (xtouch <= x + 55))   buffer_add_digit('0');//z='0';    //1 cislo z lava 40
            //if((xtouch >= x + 70) &&  (xtouch <= x + 110))  buffer_set_sign('+');//z=',';    //2 cislo z lava 90
            //v1.00x5: the "," key writes a decimal comma for the hold-off (once); elsewhere as before (+ sign)
            if((xtouch >= x + 70) &&  (xtouch <= x + 110))
            {
              if(holdoffmenuopen)
                holdoff_add_comma();
              else
                buffer_set_sign('+');//z=',';    //2 cislo z lava 90
            }
            if((xtouch >= x + 130) && (xtouch <= x + 170) && !holdoffmenuopen)  buffer_set_sign('-');//z='-';    //3 cislo z lava 150   v1.00x6: not for the hold-off
            if((xtouch >= x + 190) && (xtouch <= x + 230))  z='p';    //4 cislo z lava 210
            if((xtouch >= x + 245) && (xtouch <= x + 285))  z='T';    //4 cislo z lava 260
          }

          //v1.00x5: hold-off unit keys m (ms), u (us), n (ns)
          //v1.00x6: the 4th column top down ns / us / ms / s (keys of m / u / n / p), the chosen one marked green
          if(holdoffmenuopen && ((z == 'm') || (z == 'u') || (z == 'n') || (z == 'p')))
          {
            //if(z == 'm')      holdoff_unit = HOLDOFF_UNIT_MS;
            //else if(z == 'u') holdoff_unit = HOLDOFF_UNIT_US;
            //else if(z == 'n') holdoff_unit = HOLDOFF_UNIT_NS;
            if(z == 'm')      holdoff_unit = HOLDOFF_UNIT_NS;
            else if(z == 'u') holdoff_unit = HOLDOFF_UNIT_US;
            else if(z == 'n') holdoff_unit = HOLDOFF_UNIT_MS;
            else              holdoff_unit = HOLDOFF_UNIT_S;

            scope_keyboard_select();
          }
        }
        //Check on time per div being set
        else if((ytouch >= KEY_MENU_YPOS + 280) && (ytouch <= KEY_MENU_YPOS + KEY_MENU_HEIGHT))//80-350  
        {
          //Check if touch within this bounding box
          if((ytouch >= y + 290) && (ytouch <= y + 330))//riadok 5  310
          { 
            if(freqmenuopen)
            {
              if((xtouch >= x + 15)  && (xtouch <= x + 85))   buffer_set_number(1);//display_text(KEY_MENU_XPOS + 220, KEY_MENU_YPOS + 34, "1 Hz");    // MIN 50
              if((xtouch >= x + 115) && (xtouch <= x + 185))  buffer_set_number(1000);//display_text(KEY_MENU_XPOS + 230, KEY_MENU_YPOS + 34, "1 kHz");   // Default 150
              if((xtouch >= x + 215) && (xtouch <= x + 285))  buffer_set_number(5000000);//display_text(KEY_MENU_XPOS + 210, KEY_MENU_YPOS + 34, "5 MHz");   // MAX 250
            }
            //v1.00x5: hold-off presets 100 ns, 1 ms, 1 s
            //v1.00x6: MIN = 5 ns, Default = 1 ms, MAX = 21,474836 s (0xFFFFFFFF clocks of 5 ns rounded down to 1 us)
            if(holdoffmenuopen)
            {
              extern char  numbuffer[NUMBUF_MAX];
              extern uint8 numbuffer_len;
              uint32 k;

              if((xtouch >= x + 15)  && (xtouch <= x + 85))   { buffer_set_number(5);   holdoff_unit = HOLDOFF_UNIT_NS; }
              if((xtouch >= x + 115) && (xtouch <= x + 185))  { buffer_set_number(1);   holdoff_unit = HOLDOFF_UNIT_MS; }
#if 0
              if((xtouch >= x + 215) && (xtouch <= x + 285))
              {
                static const char maxtext[] = "21,474836";

                buffer_clear();

                for(k = 0; maxtext[k]; k++)
                  numbuffer[k] = maxtext[k];

                numbuffer[k]  = 0;
                numbuffer_len = k;
                holdoff_unit  = HOLDOFF_UNIT_S;
              }
#endif
              //v1.00x8: MAX = 21 s (owner's choice, a round value under the FPGA's 21.47 s)
              (void)k;
              (void)numbuffer;
              (void)numbuffer_len;

              if((xtouch >= x + 215) && (xtouch <= x + 285))  { buffer_set_number(21);  holdoff_unit = HOLDOFF_UNIT_S; }

              scope_keyboard_select();
            }
            if(dutymenuopen)
            {
              if((xtouch >= x + 15)  && (xtouch <= x + 85))   buffer_set_number(0);//display_text(KEY_MENU_XPOS + 220, KEY_MENU_YPOS + 34, "1 Hz");    // MIN 50
              if((xtouch >= x + 115) && (xtouch <= x + 185))  buffer_set_number(50);//display_text(KEY_MENU_XPOS + 230, KEY_MENU_YPOS + 34, "1 kHz");   // Default 150
              if((xtouch >= x + 215) && (xtouch <= x + 285))  buffer_set_number(100);//display_text(KEY_MENU_XPOS + 210, KEY_MENU_YPOS + 34, "5 MHz");   // MAX 250
            }
          } 
          //Check if touch within this bounding box
          else if((ytouch >= y + 345) && (ytouch <= y + 385))//riadok 6  365
          {
           
            if((xtouch >= x + 15)  && (xtouch <= x + 85))  buffer_backspace();  // zmaže posledný znak    // BACK
            if((xtouch >= x + 115) && (xtouch <= x + 185)) {buffer_clear(); }   // Vymaže buffer          // Clear
            if((xtouch >= x + 215) && (xtouch <= x + 285)) { break;}//int32_t val = buffer_to_int32();   // OK

          }

        }
        gen_kb_number:     //v1.01g9: the number shown again after comma / sign / unit of the generator keyboard
        ;
        //extern uint32 a,b,c,d,e,f,g,h,i,j,k;
        
        //Select the font for the texts
        display_set_font(&font_5);//3

        //Set background color 
        display_set_fg_color(GREY_COLOR); //DARKGREY_COLOR
                
        //display_set_fg_color(DARKGREY_COLOR);
        
        //Fill the background
        display_fill_rect(KEY_MENU_XPOS + 142, KEY_MENU_YPOS + 32, 145, 27);//100 35 145 21
        
        //Set color for the text
        display_set_fg_color(WHITE_COLOR);
            
        if (numbuffer_len>0) number_len = numbuffer_len - 1; else number_len = 0;
                    
        display_text(KEY_MENU_XPOS + 269-(number_len*12), KEY_MENU_YPOS + 34, numbuffer); //200

        //v1.00x5: the hold-off unit left of the number
        if(holdoffmenuopen)
          holdoff_show_unit();
      //------------------------------------------------------------------------

        //Wait until touch is released before checking on a new position
        tp_i2c_wait_for_touch_release();
      }
      else
      {
        //Touch outside the menu so wait until touch is released and then quit
        //tp_i2c_wait_for_touch_release();
        
        //fpgasettings.gen_freq = buffer_to_int32();
        
        
        //Close any of the trigger menus if open (close all menu -hold off menu....)
        if(holdoffmenuopen == 1) close_open_trigger_menus(0);
        if(freqmenuopen || dutymenuopen || amplmenuopen || offsetmenuopen || phasemenuopen) close_open_gen_menus(0);

        return;
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

//v1.00v7: a touch on the right bar of the saved frequency response / spectrum viewer (bar from scope_saved_view_right_menu)
int32 handle_saved_view_right_touch(void)
{
  display_set_screen_buffer((uint16 *)maindisplaybuffer);

  //v1.01i1: Name above Next: the name of the shown file
  if((ytouch >= 3) && (ytouch <= 57))
  {
    scope_saved_name_button(1);
    tp_i2c_wait_for_touch_release();
    scope_saved_name_button(0);

    scope_name_edit(viewtype, viewfilenumberdata[viewcurrentindex]);
    return(SAVED_VIEW_REDRAW);
  }
  //Top button: the newer file (as the saved waveform view)
  else if((ytouch >= 63) && (ytouch <= 117))
  {
    scope_next_wave_button(1);
    tp_i2c_wait_for_touch_release();
    scope_next_wave_button(0);

    if(viewcurrentindex > 0)
    {
      viewcurrentindex--;
      return(SAVED_VIEW_LOAD);
    }
  }
  //Second button: the older file
  else if((ytouch >= 123) && (ytouch <= 177))
  {
    scope_previous_wave_button(1);
    tp_i2c_wait_for_touch_release();
    scope_previous_wave_button(0);

    if(viewcurrentindex < (viewavailableitems - 1))
    {
      viewcurrentindex++;
      return(SAVED_VIEW_LOAD);
    }
  }
  else if((ytouch >= 183) && (ytouch <= 237))
  {
    scope_t_cursor_button(1);
    tp_i2c_wait_for_touch_release();
    scope_t_cursor_button(0);
    return(SAVED_VIEW_TCURSOR);
  }
  else if((ytouch >= 243) && (ytouch <= 297))
  {
    scope_v_cursor_button(1);
    tp_i2c_wait_for_touch_release();
    scope_v_cursor_button(0);
    return(SAVED_VIEW_VCURSOR);
  }
  else if((ytouch >= 303) && (ytouch <= 357))
  {
    scope_measures_button(1);
    tp_i2c_wait_for_touch_release();
    scope_measures_button(0);
    return(SAVED_VIEW_MEASURES);
  }
  //SAVE PICTURE: the screen as it is, in the picture folder of the view. Saving switches to the picture list, so the
  //list of this view is loaded again after it
  else if((ytouch >= 363) && (ytouch <= 417))
  {
    uint32 vt = viewtype;

    scope_save_picture_button(1);
    tp_i2c_wait_for_touch_release();
    scope_save_picture_button(0);

    scope_save_ask_name("SAVE PICTURE");     //v1.01i1: Ask for a name on SAVE (gone before the picture is taken)

    //v1.01k4: the screen into a copy, then the Saving window at once (as SAVE WAVE); the picture comes from the copy
    scope_shot_take();
    scope_busy_buffer(displaybuffer4);
    scope_busy_open("SAVE PICTURE", "Saving...", 0x0060A0FF);

    scope_file_busy_title = "SAVE PICTURE";     //v1.01e6: the result in a box after the picture is written
    scope_save_view_item_file(scope_picture_view_type());
    save_pending_label[0] = 0;                 //v1.01i1
    scope_shot_release();                      //v1.01k4

    if(scope_busy_is_open())
      scope_busy_done_wait("Not saved", RED_COLOR, scopesettings.confirmationmode);     //v1.01e7

    scope_file_busy_title = 0;

    viewtype = vt;
    scope_load_thumbnail_file();
    return(SAVED_VIEW_REDRAW);
  }
  //Delete this file (with confirmation), then show the next one
  else if((ytouch >= 423) && (ytouch <= 477))
  {
    scope_delete_wave_button(1);
    tp_i2c_wait_for_touch_release();
    scope_delete_wave_button(0);

    if(handle_confirm_delete() == VIEW_CONFIRM_DELETE_YES)
    {
      scope_remove_item_from_thumbnails(1);
      scope_save_thumbnail_file();

      if(viewavailableitems == 0)
        return(SAVED_VIEW_EXIT);

      if(viewcurrentindex >= viewavailableitems)
        viewcurrentindex = viewavailableitems - 1;

      return(SAVED_VIEW_LOAD);
    }

    return(SAVED_VIEW_REDRAW);
  }

  tp_i2c_wait_for_touch_release();
  return(SAVED_VIEW_NONE);
}

void handle_right_basic_menu_touch(void)
{
  //Check if run/stop or page up button is touched
  if((ytouch >= 63) && (ytouch <= 117))
  {
    //Check on wave view state(Scope mode) for which button is shown
    if(!scopesettings.waveviewmode)
    {
      //Run/stop so highlight that button if touched
      scope_run_stop_button(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Toggle the run state
      scopesettings.runstate ^= 1;
      
      //Button back to inactive state
      scope_run_stop_button(0);

      //When the scope is switched back to running state, change the sample rate to the current time per div setting
      if(scopesettings.runstate)//ok
      {
        //v1.00x9: the first trigger after RUN is not held off
        fpga_holdoff_clear_request();

        //v1.00z1: RUN starts a new logger roll record
        if(scope_roll_live())
          scope_roll_restart();

        //Long time base - set other values and clear view area
        //if(scopesettings.long_mode) scope_preset_values(); 
        //set other values and clear view area
        scope_preset_values(); 
   
        //Show this on the screen
        scope_acqusition_settings(0);
        
        //Match the volts per division settings for both channels
        //Is needed when vertical zoom has been used
        match_volt_per_div_settings(&scopesettings.channel1);
        match_volt_per_div_settings(&scopesettings.channel2);
      }

      //Display the changed state
      scope_run_stop_text();
    }
    else
    {
      //Previous waveform so highlight that button if touched
      scope_next_wave_button(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Button back to inactive state
      scope_next_wave_button(0);

      //Check if not on first item
      if(viewcurrentindex > 0)
      {
        //Select the previous one
        viewcurrentindex--;

        //Load the waveform data for the newly selected item
        if(scope_load_trace_data() == VIEW_TRACE_LOAD_ERROR)
        {
          //On error signal need to return to main item view mode
          scopesettings.waveviewmode = 0;
        }
      }
    }
  }
  //Check if auto set or page down button is touched
  else if((ytouch >= 123) && (ytouch <= 177))
  {
    //Check on wave view state (Skope mode) for which button is shown
    if(!scopesettings.waveviewmode)
    {
      //Auto set so highlight that button if touched
      scope_auto_set_button(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Button back to inactive state
      scope_auto_set_button(0);

      //v1.00r2: the spectrum analyser view has its own auto set (spectrum settings only, no volts per division)
      if(spectrum_is_active() && !scopesettings.waveviewmode) spectrum_autoset();
      //v1.00t1: the frequency response view's own auto set
      else if(bode_is_active() && !scopesettings.waveviewmode) bode_autoset();
      //Short time base run auto setup
      else if(!scopesettings.long_mode) scope_do_auto_setup();
    }
    else
    {
      //Next waveform so highlight that button if touched
      scope_previous_wave_button(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Button back to inactive state
      scope_previous_wave_button(0);

      //Check if not on last item
      //Index starts on zero, available items on 1
      if(viewcurrentindex < (viewavailableitems - 1))
      {
        //Select the next one
        viewcurrentindex++;
        
        //Load the waveform data for the newly selected item
        if(scope_load_trace_data() == VIEW_TRACE_LOAD_ERROR)
        {
          //On error signal need to return to main item view mode
          scopesettings.waveviewmode = 0;
        }
      }
    }
  }
  //Check if time cursor button is touched
  else if((ytouch >= 183) && (ytouch <= 237))
  {
    //Highlight the button if touched
    scope_t_cursor_button(1);

    //Go and setup the t_cursor menu
    //scope_open_t_cursor_menu();
    
    //Wait until touch is released
    tp_i2c_wait_for_touch_release();

    //Button back to inactive state
    scope_t_cursor_button(0);

    //Toggle the enable setting (v1.00r8: the spectrum analyser view has its own frequency cursor setting)
    if(spectrum_is_active() && !scopesettings.waveviewmode) spectrum_toggle_cursor(0);
    else if(bode_is_active() && !scopesettings.waveviewmode) bode_toggle_cursor();   //v1.00t1
    else scopesettings.timecursorsenable ^= 1;
    
    //Draw the cursor lines
    //scope_update_cursor_possition();
    if(scopesettings.long_mode && (!scopesettings.waveviewmode)) scope_preset_values();
    
  }
  //Check if volt cursor button is touched
  else if((ytouch >= 243) && (ytouch <= 297))
  {
    //Highlight the button if touched
    scope_v_cursor_button(1);
    
    //Go and setup the v_cursor menu
    //scope_open_v_cursor_menu();

    //Wait until touch is released
    tp_i2c_wait_for_touch_release();

    //Button back to inactive state
    scope_v_cursor_button(0);

    //Toggle the enable setting (v1.00r8: the spectrum analyser view has its own level cursor setting)
    if(spectrum_is_active() && !scopesettings.waveviewmode) spectrum_toggle_cursor(1);
    //else scopesettings.voltcursorsenable ^= 1;
    else if(!(bode_is_active() && !scopesettings.waveviewmode)) scopesettings.voltcursorsenable ^= 1;     //v1.00y5: nothing in Bode
        
    //Draw the cursor lines
    //scope_update_cursor_possition();
    if(scopesettings.long_mode && (!scopesettings.waveviewmode)) scope_preset_values();
  }
  //Check if measures button is touched
  else if((ytouch >= 303) && (ytouch <= 357))
  {
    //Highlight the button if touched
    scope_measures_button(1);

    //Wait until touch is released
    tp_i2c_wait_for_touch_release();

    //Button back to inactive state
    scope_measures_button(0);

    //v1.00r4: the spectrum analyser view has its own measures menu (the readouts above the plot)
    if(spectrum_is_active() && !scopesettings.waveviewmode)
    {
      spectrum_open_measures_menu();
      return;
    }

    //v1.00t1: no measures menu in the frequency response view (its readouts are at the top); v1.00u2: the button is
    //Clear chart there
    if(bode_is_active() && !scopesettings.waveviewmode)
    {
      bode_clear_chart();
      return;
    }

    //Save the screen rectangle where the menu will be displayed
    display_set_destination_buffer(displaybuffer2);
    //display_copy_rect_from_screen(231, 263, 501, 215);//499 214
    //display_copy_rect_from_screen(232, 232, 499, 246);//499 214
    display_copy_rect_from_screen(232, MEASURES_STRIP_Y, 499, 276);   //v1.00s5: with the transparent switch strip

    //Go and setup the measurements menu
    scope_open_measures_menu();

    //Go and handle the menu touch
    handle_measures_menu_touch();

    //Restore the screen when done
    display_set_source_buffer(displaybuffer2);
    //display_copy_rect_to_screen(231, 263, 501, 215);//499 214
    //display_copy_rect_to_screen(232, 232, 499, 246);//499 214
    display_copy_rect_to_screen(232, MEASURES_STRIP_Y, 499, 276);     //v1.00s5: with the transparent switch strip
  }
  //Check if save picture button is touched
  else if((ytouch >= 363) && (ytouch <= 417))
  {
    //Highlight the button if touched
    scope_save_picture_button(1);
    
    //Wait until touch is released
    tp_i2c_wait_for_touch_release();

    //Button back to inactive state
    scope_save_picture_button(0);
    
    //Save the picture on the SD card
    scope_save_ask_name("SAVE PICTURE");     //v1.01i1: Ask for a name on SAVE (gone before the picture is taken)

    //v1.01k4: the screen into a copy, then the Saving window at once (as SAVE WAVE); the picture comes from the copy
    scope_shot_take();
    scope_busy_buffer(displaybuffer4);
    scope_busy_open("SAVE PICTURE", "Saving...", 0x0060A0FF);

    scope_file_busy_title = "SAVE PICTURE";     //v1.01e6: the result in a box after the picture is written (not before: it would be in it)
    scope_save_view_item_file(scope_picture_view_type());   //v1.00v5: in the folder of the active view
    save_pending_label[0] = 0;                 //v1.01i1
    scope_shot_release();                      //v1.01k4

    if(scope_busy_is_open())
      scope_busy_done_wait("Not saved", RED_COLOR, scopesettings.confirmationmode);     //v1.01k4: as SAVE WAVE

    scope_file_busy_title = 0;
  }
  //Check if save or delete wave button is touched
  else if((ytouch >= 423) && (ytouch <= 477))
  {
    //Check on wave view state (Scope mode) for which button is shown
    if(!scopesettings.waveviewmode)
    {
      //Save wave so highlight that button if touched
      scope_save_wave_button(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Button back to inactive state
      scope_save_wave_button(0);

      //Save the waveform on the SD card (v1.00v3: the sweep table in the frequency response view, the spectra in the
      //spectrum view)
      //v1.01i1: Ask for a name on SAVE
      scope_save_ask_name(bode_is_active() ? "SAVE BODE" : spectrum_is_active() ? "SAVE SPECTRUM" : "SAVE WAVE");

      //v1.01e6: the box at once ("Saving..."), the result in it
      scope_busy_buffer(displaybuffer4);
      scope_busy_open("SAVE WAVE", "Saving...", 0x0060A0FF);
      scope_file_busy_title = "SAVE WAVE";
      scope_save_view_item_file(bode_is_active() ? VIEW_TYPE_BODE : spectrum_is_active() ? VIEW_TYPE_SPECTRUM : VIEW_TYPE_WAVEFORM);
      save_pending_label[0] = 0;     //v1.01i1

      if(scope_busy_is_open())
        scope_busy_done_wait("Not saved", RED_COLOR, scopesettings.confirmationmode);     //v1.01e7

      scope_file_busy_title = 0;
    }
    else
    {
      //Delete wave so highlight that button if touched
      scope_delete_wave_button(1);

      //Wait until touch is released
      tp_i2c_wait_for_touch_release();

      //Button back to inactive state
      scope_delete_wave_button(0);

      //Ask user for confirmation of the delete
      if(handle_confirm_delete() == VIEW_CONFIRM_DELETE_YES)
      {
        //Need to remove this item from the thumbnails
        scope_remove_item_from_thumbnails(1);

        //save the thumbnail file
        scope_save_thumbnail_file();

        //No more items available then return
        if(viewavailableitems == 0)
        {
          //Signal need to return to main item view mode
          scopesettings.waveviewmode = 0;
        }
        else
        {
          //Otherwise need to see if there is a next image to display or the previous one needs to be used
          if(viewcurrentindex >= viewavailableitems)
          {
            //Use the last available one
            //Index starts on zero, available items on 1
            viewcurrentindex = viewavailableitems - 1;
          }

          //Load the waveform data for the newly selected item
          if(scope_load_trace_data() == VIEW_TRACE_LOAD_ERROR)
          {
            //On error signal need to return to main item view mode
            scopesettings.waveviewmode = 0;
          }
        }
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void handle_right_volts_div_menu_touch(void)
{
  //v1.01b3: the decoder buttons under CTRL (only on the V/div page, not in the spectrum / Bode views)
#if 0 //v1.01f3: Decode 60..105 / List 115..160, the borders in the middle of the gaps (55..109 / 110..164)
  if((scopesettings.rightmenustate == 1) && !spectrum_is_active() && !bode_is_active() && (ytouch >= 57) && (ytouch <= 151))
  {
    if(ytouch < 106)
#endif
  if((scopesettings.rightmenustate == 1) && !spectrum_is_active() && !bode_is_active() && (ytouch >= RDEC_HIT_TOP) && (ytouch <= RDEC_HIT_BOTTOM))
  {
    if(ytouch < RDEC_HIT_SPLIT)
    {
      scope_right_decoder_button(1);
      tp_i2c_wait_for_touch_release();

      //v1.01b6: with Settings > Measure > Decoder "Decode button switches on" a tap switches the decoder on too
      if(scope_dec_btn_on && !scope_i2c_enabled)
        scope_i2c_enabled = 1;

      scope_i2c_settings_window();
      scope_right_decoder_button(0);
    }
    else
    {
      scope_right_list_button(1);
      tp_i2c_wait_for_touch_release();
      scope_i2c_list();
      scope_right_list_button(0);
    }
    return;
  }

  //v1.00y3: in the frequency response view the V/div is set by hand only with CH range Manual
  if(bode_is_active() && !scopesettings.waveviewmode && !bode_range_manual())
  {
    tp_i2c_wait_for_touch_release();
    return;
  }

  //v1.01f2: the channel strip switches the two buttons of its channel between V/div and the DC offset (Offset + / -);
  //in the offset mode the buttons move the DC offset (scope_channel_offset_buttons, held: repeats)
  if((scopesettings.rightmenustate == 1) && !scopesettings.waveviewmode && !spectrum_is_active() && !bode_is_active())
  {
    PCHANNELSETTINGS cs;
    uint32 ch;

    for(ch = 0; ch < 2; ch++)
    {
      int32 y0 = ch ? CH2_VOLT_DIV_MENU_YPOS : CH1_VOLT_DIV_MENU_YPOS;

      cs = ch ? &scopesettings.channel2 : &scopesettings.channel1;

      if(VDIV_HIT_STRIP(y0))
      {
        scope_ofs_mode[ch] ^= 1;
        scope_channel_sensitivity_control(cs, 0, 0);
        tp_i2c_wait_for_touch_release();
        return;
      }

      if(scope_ofs_mode[ch] && (VDIV_HIT_PLUS(y0) || VDIV_HIT_MINUS(y0)))
      {
        scope_channel_offset_buttons(cs, VDIV_HIT_MINUS(y0) ? 1 : 0);
        return;
      }
    }
  }

  //Check if channel 1 V+ button is touched
#if 0     //v1.01f2: fixed range for the 46 high buttons
  if((ytouch >= 153) && (ytouch <= 204))   //v1.01b5: was 150 - 200//78 - 140 v1.01b3: was 93 - 155
#endif
  if(VDIV_HIT_PLUS(CH1_VOLT_DIV_MENU_YPOS))     //v1.01f4: 161 - 211
  {
    //Highlight the button if touched
    scope_channel_sensitivity_control(&scopesettings.channel1, 0, 1);

    //Wait until touch is released
    tp_i2c_wait_for_touch_release();

    //Button back to inactive state
    scope_channel_sensitivity_control(&scopesettings.channel1, 0, 0);

    //Only if channel is enabled
    if(scopesettings.channel1.enable)
    {
    //--------------------------------------------------------------------------    
      if(scopesettings.rightmenustate == 1)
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
    //--------------------------------------------------------------------------
#if 0 //v1.01f3: manual DC shift calibration removed (per-range steps of the base calibration)
      if(scopesettings.rightmenustate == 2)
      {//change value for - center position on signal
          if (scopesettings.channel1.dc_shift_center < 200) scopesettings.channel1.dc_shift_center++;
          scope_channel_dcshift_value();
          //scope_do_auto_setup();
      }
    //-------------------------------------------------------------------------- 
      if(scopesettings.rightmenustate == 3)
      {//change value for - size of signal
          if (scopesettings.channel1.dc_shift_size < 250) scopesettings.channel1.dc_shift_size++;
          scope_channel_dcshift_value();
      }
    //-------------------------------------------------------------------------- 
      if(scopesettings.rightmenustate == 4)
      {//change value for - measurement value of signal
          if (scopesettings.channel1.dc_shift_value < 450) scopesettings.channel1.dc_shift_value++;
          scope_channel_dcshift_value();
      }
#endif
    //-------------------------------------------------------------------------- 
    }
  }
  //Check if channel 1 V- button is touched
#if 0     //v1.01f2: fixed range for the 46 high buttons
  else if((ytouch >= 228) && (ytouch <= 280))   //v1.01b5: was 224 - 276//163-223 v1.01b3: was 178 - 238
#endif
  else if(VDIV_HIT_MINUS(CH1_VOLT_DIV_MENU_YPOS))     //v1.01f4: 240 - 291
  {
    //Highlight the button if touched
    scope_channel_sensitivity_control(&scopesettings.channel1, 1, 1);

    //Wait until touch is released
    tp_i2c_wait_for_touch_release();

    //Button back to inactive state
    scope_channel_sensitivity_control(&scopesettings.channel1, 1, 0);

    //Only if channel is enabled
    if(scopesettings.channel1.enable)
    {
      if(scopesettings.rightmenustate == 1)
      {
        //Check if setting not already on min
        if(scopesettings.channel1.displayvoltperdiv > 0)
        {
            //Original code has some limit on updating when the scope is not running on the time base setting or a previous stored volts per div setting
            //The latter maybe has to do with a stored wave that is being looked at
            //For now just allowing constant change within the max limit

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
    //--------------------------------------------------------------------------
#if 0 //v1.01f3: manual DC shift calibration removed (per-range steps of the base calibration)
      if(scopesettings.rightmenustate == 2)
      {//change value for - center position on signal
          if (scopesettings.channel1.dc_shift_center > 100) scopesettings.channel1.dc_shift_center--;
          scope_channel_dcshift_value();
          //scope_do_auto_setup();
      }
    //-------------------------------------------------------------------------- 
      if(scopesettings.rightmenustate == 3)
      {//change value for - size of signal
          if (scopesettings.channel1.dc_shift_size > 150) scopesettings.channel1.dc_shift_size--;
          scope_channel_dcshift_value();
      }
    //-------------------------------------------------------------------------- 
      if(scopesettings.rightmenustate == 4)
      {//change value for - measurement value of signal
          if (scopesettings.channel1.dc_shift_value > 300) scopesettings.channel1.dc_shift_value--;
          scope_channel_dcshift_value();
      }
#endif
    //-------------------------------------------------------------------------- 
    }
  }
 
  //Check if channel 2 V+ button is touched
#if 0     //v1.01f2: fixed range for the 46 high buttons
  else if((ytouch >= 288) && (ytouch <= 342))   //v1.01b5: was 286 - 340   //v1.01b3: was 258 - 320
#endif
  else if(VDIV_HIT_PLUS(CH2_VOLT_DIV_MENU_YPOS))     //v1.01f4: 292 - 342
  {
    //Highlight the button if touched
    scope_channel_sensitivity_control(&scopesettings.channel2, 0, 1);

    //Wait until touch is released
    tp_i2c_wait_for_touch_release();

    //Button back to inactive state
    scope_channel_sensitivity_control(&scopesettings.channel2, 0, 0);

    //Only if channel is enabled
    if(scopesettings.channel2.enable)
    {
    //--------------------------------------------------------------------------    
      if(scopesettings.rightmenustate == 1)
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
    //--------------------------------------------------------------------------
#if 0 //v1.01f3: manual DC shift calibration removed (per-range steps of the base calibration)
      if(scopesettings.rightmenustate == 2)
      {//change value for - center position on signal
          if (scopesettings.channel2.dc_shift_center < 200) scopesettings.channel2.dc_shift_center++;
          scope_channel_dcshift_value();
      }
    //-------------------------------------------------------------------------- 
      if(scopesettings.rightmenustate == 3)
      {//change value for - size of signal
          if (scopesettings.channel2.dc_shift_size < 250) scopesettings.channel2.dc_shift_size++;
          scope_channel_dcshift_value();
      }
    //-------------------------------------------------------------------------- 
      if(scopesettings.rightmenustate == 4)
      {//change value for - measurement value of signal
          if (scopesettings.channel2.dc_shift_value < 450) scopesettings.channel2.dc_shift_value++;
          scope_channel_dcshift_value();
      }
#endif
    //-------------------------------------------------------------------------- 
    }
  }
  //Check if channel 2 V- button is touched
#if 0     //v1.01f2: fixed range for the 46 high buttons
  else if((ytouch >= 364) && (ytouch <= 418))   //v1.01b5: was 362 - 416   //v1.01b3: was 343 - 403
#endif
  else if(VDIV_HIT_MINUS(CH2_VOLT_DIV_MENU_YPOS))     //v1.01f4: 371 - 422
  {
    //Highlight the button if touched
    scope_channel_sensitivity_control(&scopesettings.channel2, 1, 1);

    //Wait until touch is released
    tp_i2c_wait_for_touch_release();

    //Button back to inactive state
    scope_channel_sensitivity_control(&scopesettings.channel2, 1, 0);

    //Only if channel is enabled
    if(scopesettings.channel2.enable)
    {
      if(scopesettings.rightmenustate == 1)
      {
        //Check if setting not already on min
        if(scopesettings.channel2.displayvoltperdiv > 0)
        {
            //Original code has some limit on updating when the scope is not running on the time base setting or a previous stored volts per div setting
            //The latter maybe has to do with a stored wave that is being looked at
            //For now just allowing constant change within the max limit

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
    //--------------------------------------------------------------------------
#if 0 //v1.01f3: manual DC shift calibration removed (per-range steps of the base calibration)
      if(scopesettings.rightmenustate == 2)
      {//change value for - center position on signal
          if (scopesettings.channel2.dc_shift_center > 100) scopesettings.channel2.dc_shift_center--;
          scope_channel_dcshift_value();
      }
    //-------------------------------------------------------------------------- 
      if(scopesettings.rightmenustate == 3)
      {//change value for - size of signal
          if (scopesettings.channel2.dc_shift_size > 150) scopesettings.channel2.dc_shift_size--;
          scope_channel_dcshift_value();
      }
    //-------------------------------------------------------------------------- 
      if(scopesettings.rightmenustate == 4)
      {//change value for - measurement value of signal
          if (scopesettings.channel2.dc_shift_value > 300) scopesettings.channel2.dc_shift_value--;
          scope_channel_dcshift_value();
      }
#endif
    //-------------------------------------------------------------------------- 
    }
  }
  
  //-**********************************************************************************************************
  /*
  //Check if channel 2 V+ button is touched
  else if((ytouch >= 258) && (ytouch <= 320))
  {

    if (scopesettings.channel1.dcoffset<1000) scopesettings.channel1.dcoffset+=5; 
    //Wait until touch is released
    tp_i2c_wait_for_touch_release();
    fpga_set_channel_offset(&scopesettings.channel1);
    
    //scopesettings.channel1.traceposition -= scopesettings.channel1.dcoffset/2;


  }
  //Check if channel 2 V- button is touched
  else if((ytouch >= 343) && (ytouch <= 403))
  {
    if (scopesettings.channel1.dcoffset>-1000) scopesettings.channel1.dcoffset-=5; 
    //Wait until touch is released
    tp_i2c_wait_for_touch_release();
    fpga_set_channel_offset(&scopesettings.channel1);
    
    //scopesettings.channel1.traceposition += scopesettings.channel1.dcoffset/2;

   
  }
   */
  
  //-**********************************************************************************************************
  //Check if 50% trigger or show grid button is touched or calibration value menu
#if 0     //v1.01f2: up to the 46 high CH2 V- button
  else if((ytouch >= 420) && (ytouch <= 477))   //v1.01b3: was 423
#endif
  else if((ytouch >= VDIV_50_TOP) && (ytouch <= 477))     //v1.01f3: 423, under the 46 high CH2 V- button
  {
    //Check on wave view state (Scope mode) for which button is shown
    if(!scopesettings.waveviewmode)
    {   
      if(scopesettings.rightmenustate == 1)
      {
        //50% trigger so highlight that button if touched
        scope_50_percent_trigger_button(1);

        //Wait until touch is released
        tp_i2c_wait_for_touch_release();

        //Button back to inactive state
        scope_50_percent_trigger_button(0);

        //Only when scope is running
        if(scopesettings.runstate)//ok
            {
            //Set the trigger level for the active trigger channel
            scope_do_50_percent_trigger_setup();

            //v1.01i1: show the new level as the line and its voltage for 1.5 s
            scope_trigger_text_show();
            }
      }
#if 0 //v1.01f3: manual DC shift calibration removed (per-range steps of the base calibration)
      else
      //-------------------------------------------------------
      if(scopesettings.rightmenustate == 2)
      {
        //Show next so highlight that button if touched
        scope_next_cal_button(1);

        //Wait until touch is released
        tp_i2c_wait_for_touch_release();

        //Button back to inactive state
        scope_next_cal_button(0);
      
        //Switch to next page
        scopesettings.rightmenustate = 3;
        scope_channel_dcshift_value();
      }else    
      //-------------------------------------------------------
      if(scopesettings.rightmenustate == 3)
      {
        //Show next so highlight that button if touched
        scope_next_cal_button(1);

        //Wait until touch is released
        tp_i2c_wait_for_touch_release();

        //Button back to inactive state
        //scope_next_cal_button(0);
        //Button back to inactive state
        scope_end_cal_button(0);
      
        //Switch to next page
        scopesettings.rightmenustate = 4;
        scope_channel_dcshift_value();
      }else 
      //-------------------------------------------------------
      if(scopesettings.rightmenustate == 4)
      {
        //Show end so highlight that button if touched
        scope_end_cal_button(1);

        //Wait until touch is released
        tp_i2c_wait_for_touch_release();

        //Button back to inactive state
        scope_end_cal_button(0);
        
        //save calibration data
        scope_save_input_calibration_data();
        
        //end of dc shift calibration, flag to zero
        //dc_shift_cal = 0;
      
        //Switch to normal right scope menu
        scopesettings.rightmenustate = 0;
        
        //Display the changed state
        scope_setup_right_control_menu();
      }
#endif
      //------------------------------------------------------------------
      
      
      
    }
    else
    { 
      if(scopesettings.rightmenustate == 1)
      {
        //Show grid so highlight that button if touched
        scope_show_grid_button(1);

        //Wait until touch is released
        tp_i2c_wait_for_touch_release();

        //Button back to inactive state
        scope_show_grid_button(0);
      
        //Toggle the gird enable status
        scopesettings.gridenable ^= 1;
      }
      
    }   
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

const TOUCHCOORDS measures_item_touch_coords[2][12] =
{
  {
    //Channel 1 coordinates are on the left
    {232, 293, 297, 355}, {295, 355, 297, 355}, {357, 417, 297, 355}, {419, 480, 297, 355},
    {232, 293, 357, 415}, {295, 355, 357, 415}, {357, 417, 357, 415}, {419, 480, 357, 415},
    {232, 293, 417, 476}, {295, 355, 417, 476}, {357, 417, 417, 476}, {419, 480, 417, 476},
  },
  {
    //Channel 2 coordinates are on the right
    {482, 543, 297, 355}, {545, 605, 297, 355}, {607, 667, 297, 355}, {669, 729, 297, 355},
    {482, 543, 357, 415}, {545, 605, 357, 415}, {607, 667, 357, 415}, {669, 729, 357, 415},
    {482, 543, 417, 476}, {545, 605, 417, 476}, {607, 667, 417, 476}, {669, 729, 417, 476},
  }
};

//----------------------------------------------------------------------------------------------------------------------------------

void handle_measures_menu_touch(void)
{
  int channel;
  int item;
  int found;

  //Stay in the menu as long as there is no touch outside the menu
  while(1)
  {
    //Scan the touch panel for touch
    tp_i2c_read_status();

    //Check if there is touch
    if(havetouch)
    {
      //scope_test_TP();
      
      //v1.00s5: the transparent measurements switch in the strip above the menu
      if((xtouch >= 232) && (xtouch <= 730) && (ytouch >= MEASURES_STRIP_Y) && (ytouch < 232))
      {
        scopesettings.transparentmeasures ^= 1;
        scope_measures_transparent_item();
        tp_i2c_wait_for_touch_release();
      }
      //Check if touch within the menu field
      else if((xtouch >= 232) && (xtouch <= 730) && (ytouch >= 232) && (ytouch <= 477))//231-730 264-477
      {
        found = 0;
        channel = 0;

        //Check the touch positions for the separate items until one is found
        while((found == 0) && (channel < 2))
        {
                   //--------------- Only select ch1 or ch2 and all & clear & hide -------------------------------------------------  
         //Check press button select all and clear for ch1 a ch2
         if((ytouch >= 232) && (ytouch <= 264))
         {
            if((xtouch >= 235) && (xtouch <= 285))  //ref1 button
            {scopesettings.source1_measures = 1; scope_source1_measures_menu_item();}
           
            if((xtouch >= 295) && (xtouch <= 355))  //ref2 button
            {scopesettings.source1_measures = 2; scope_source1_measures_menu_item();}

            if((xtouch >= 357) && (xtouch <= 417))  //ref3 button
            {scopesettings.source1_measures = 3; scope_source1_measures_menu_item();}

            if((xtouch >= 419) && (xtouch <= 480))  //ref4 button
            {scopesettings.source1_measures = 4; scope_source1_measures_menu_item();}     
            
            if((xtouch >= 485) && (xtouch <= 535))  //ref5 button
            {scopesettings.source2_measures = 1; scope_source2_measures_menu_item();}

            if((xtouch >= 545) && (xtouch <= 605))  //ref6 button
            {scopesettings.source2_measures = 2; scope_source2_measures_menu_item();} 

            if((xtouch >= 607) && (xtouch <= 667))  //ref7 button  
            {scopesettings.source2_measures = 3; scope_source2_measures_menu_item();}

            if((xtouch >= 669) && (xtouch <= 729))   //ref8 button 
            {scopesettings.source2_measures = 4; scope_source2_measures_menu_item();}  
         }
         
         //--------------- Only select ch1 or ch2 and all & clear & hide -------------------------------------------------  
         //Check press button select all and clear for ch1 a ch2
         if((ytouch >= 264) && (ytouch <= 295))
         {
            if((xtouch >= 235) && (xtouch <= 285))  //ch1 button open menu ch1-ref1-ref2-ref3-ref4
            {scopesettings.source1_measures = 0; scope_source1_measures_menu_item();}
           
            if((xtouch >= 295) && (xtouch <= 355))  //select ALL ch1 button
            {for (int j=0; j<12;j++) {scopesettings.measuresstate[0][j] = 1;scope_measures_menu_item(0,j);}}

            if((xtouch >= 357) && (xtouch <= 417))  //clear ch1 button
            {for (int j=0; j<12;j++) {scopesettings.measuresstate[0][j] = 0;scope_measures_menu_item(0,j);}}

            if((xtouch >= 419) && (xtouch <= 480))  //hide ch1
            { scopesettings.hide_values_CH1 ^= 1; scope_hide_measures_menu_item(); tp_i2c_wait_for_touch_release();}      
            
            if((xtouch >= 485) && (xtouch <= 535))  //ch2 button
            {scopesettings.source2_measures = 0; scope_source2_measures_menu_item();}

            if((xtouch >= 545) && (xtouch <= 605))  //select ALL ch2 button
            {for (int j=0; j<12;j++) {scopesettings.measuresstate[1][j] = 1;scope_measures_menu_item(1,j);}}

            if((xtouch >= 607) && (xtouch <= 667))  //clear ch2 button   
            {for (int j=0; j<12;j++) {scopesettings.measuresstate[1][j] = 0;scope_measures_menu_item(1,j);}}

            if((xtouch >= 669) && (xtouch <= 729))
            { scopesettings.hide_values_CH2 ^= 1; scope_hide_measures_menu_item(); tp_i2c_wait_for_touch_release();}   
         }
         //------------------------------------------------------------------------------------------------
                    
          item = 0;

          //For each channel 12 items
          while((found == 0) && (item<12))
          {
            //Check if touch is on this item
            if((xtouch >= measures_item_touch_coords[channel][item].x1) && (xtouch <= measures_item_touch_coords[channel][item].x2) &&
               (ytouch >= measures_item_touch_coords[channel][item].y1) && (ytouch <= measures_item_touch_coords[channel][item].y2))
            {
              //Toggle the item
              scopesettings.measuresstate[channel][item] ^= 1;

              //There is an array for showing the items on screen. It works on a first come first serve system.
              //It looks for the first free spot and inserts itself there. This gives a messy image of the two channels interleaving with settings
              //On disable the list is shifted to fill the gap
              //For this an items in list counter might be useful

              //A nicer setup is to reserve separate sections per channel on the screen for the enabled items and always show them in a fixed
              //order. Makes reading them easier
              
              //Draw the changed item
              scope_measures_menu_item(channel, item);

              //Signal item found
              found = 1;
            }

            //Next item
            item++;
          }

          //Next channel
          channel++;
        }

        //Wait until touch is released before checking on a new position
        tp_i2c_wait_for_touch_release();
      }
      else
      {
        //Touch outside the menu so wait until touch is released and then quit
        tp_i2c_wait_for_touch_release();

        return;
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

const TOUCHCOORDS view_item_touch_coords[16] =
{
  {  4, 178,   4, 116}, {186, 360,   4, 116}, {368, 542,   4, 116}, {550, 726,   4, 116},
  {  4, 178, 124, 236}, {186, 360, 124, 236}, {368, 542, 124, 236}, {550, 726, 124, 236},
  {  4, 178, 244, 356}, {186, 360, 244, 356}, {368, 542, 244, 356}, {550, 726, 244, 356},
  {  4, 178, 364, 476}, {186, 360, 364, 476}, {368, 542, 364, 476}, {550, 726, 364, 476},
};

//----------------------------------------------------------------------------------------------------------------------------------

void handle_view_mode_touch(void)
{
  int32 index;
  int32 found;

  //Stay in this mode as long as the return is not touched
  while(1)
  {
    //Read the touch panel status
    tp_i2c_read_status();

    //Check if the panel is touched
    if(havetouch)
    {
      //Check if touch is in right menu area.
      if((xtouch >= 730))
      {
        //Check if the return button is touched
        //v1.01i1: 8 buttons 52 high every 59 pixels (Name and Export under Return); was 4 .. 76
        if((ytouch >= 3) && (ytouch <= 60))
        {
          //Highlight the button to show it is touched
          scope_return_button(1);
          
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          //Back to inactive state
          scope_return_button(0);
          
          //Set other values and clear view area
          scope_preset_values();
          
          //DOne with item view so return
          return;
        }
        //v1.01i1: Name of the one selected file
        else if((ytouch >= 62) && (ytouch <= 119))
        {
          if(scope_list_selected_count() == 1)
          {
            scope_name_button(1);
            tp_i2c_wait_for_touch_release();
            scope_name_button(0);

            for(index = 0; index < viewitemsonpage; index++)
            {
              if(viewitemselected[index] == VIEW_ITEM_SELECTED_DISPLAYED)
              {
                scope_name_edit(viewtype, viewfilenumberdata[index + (viewpage * VIEW_ITEMS_PER_PAGE)]);
                break;
              }
            }

            //One file of the whole list (Select all with a single file)
            if((index >= viewitemsonpage) && (viewavailableitems == 1))
              scope_name_edit(viewtype, viewfilenumberdata[0]);

            memset(viewitemselected, VIEW_ITEM_NOT_SELECTED, VIEW_ITEMS_PER_PAGE);
            viewselectmode = VIEW_SELECT_NONE;
            scope_setup_right_file_menu();
            scope_display_thumbnails();
          }
        }
        //v1.01i1: Export of the selected files (\export\<folder>\, CSV and / or a copy with the name)
        else if((ytouch >= 121) && (ytouch <= 178))
        {
          if(scope_list_selected_count() > 0)
          {
            scope_export_button(1);
            tp_i2c_wait_for_touch_release();
            scope_export_button(0);

            scope_export_selected();

            memset(viewitemselected, VIEW_ITEM_NOT_SELECTED, VIEW_ITEMS_PER_PAGE);
            viewselectmode = VIEW_SELECT_NONE;
            scope_setup_right_file_menu();
            scope_display_thumbnails();
          }
        }
        //Else check if the select all button is touched
        else if((ytouch >= 180) && (ytouch <= 237))     //v1.01i1: was 84 .. 156
        {
          //Highlight the button
          scope_select_all_button(1);
          
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
          
          //Deselect the possibly enabled select button
          scope_select_button(0);

          //Depending on the state take action
          if((viewselectmode == VIEW_SELECT_NONE) || (viewselectmode == VIEW_SELECT_INDIVIDUAL))
          {
            //Enable the button
            scope_select_all_button(2);

            //Switch to all items selected mode
            viewselectmode = VIEW_SELECT_ALL;

            //Make sure all selected signs are displayed
            for(index=0;index<viewitemsonpage;index++)
            {
              //Check if the selected sign is not selected
              if(viewitemselected[index] == VIEW_ITEM_NOT_SELECTED)
              {
                //If so make sure it gets displayed
                viewitemselected[index] = VIEW_ITEM_SELECTED_NOT_DISPLAYED;
              }
            }
          }
          else
          {
            //Make sure the button is no longer highlighted
            scope_select_all_button(0);

            //Switch to all items deselected mode
            viewselectmode = VIEW_SELECT_NONE;

            //Not in a selected mode any more so clear the active selected signs
            for(index=0;index<viewitemsonpage;index++)
            {
              //Check if the selected sign is actually displayed
              if(viewitemselected[index] == VIEW_ITEM_SELECTED_DISPLAYED)
              {
                //If so make sure it gets cleared
                viewitemselected[index] = VIEW_ITEM_NOT_SELECTED_DISPLAYED;
              }
            }
          }

          //Update the selected signs
          scope_display_selected_signs();
          scope_name_button(0); scope_export_button(0);     //v1.01i1: active by the selection
        }
        //Else check if the select button is touched
        else if((ytouch >= 239) && (ytouch <= 296))     //v1.01i1: was 164 .. 236
        {
          //Highlight the button to show it is touched
          scope_select_button(1);
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
          
          //Deselect the possibly highlighted select all button
          scope_select_all_button(0);

          //Check if all items are selected or select mode is on
          if(viewselectmode)
          {
            //Make sure the select button is not highlighted
            scope_select_button(0);

            //Switch to all items deselected mode
            viewselectmode = VIEW_SELECT_NONE;

            //Not in a selected mode any more so clear the active selected signs
            for(index=0;index<viewitemsonpage;index++)
            {
              //Check if the selected sign is actually displayed
              if(viewitemselected[index] == VIEW_ITEM_SELECTED_DISPLAYED)
              {
                //If so make sure it gets cleared
                viewitemselected[index] = VIEW_ITEM_NOT_SELECTED_DISPLAYED;
              }
            }
          }
          else
          {
            //Nothing selected so switch to individual select mode
            viewselectmode = VIEW_SELECT_INDIVIDUAL;

            //Highlight the select button
            scope_select_button(2);
          }

          //Update the selected signs
          scope_display_selected_signs();
          scope_name_button(0); scope_export_button(0);     //v1.01i1: active by the selection
        }
        //Else check if the delete button is touched
        else if((ytouch >= 298) && (ytouch <= 355))     //v1.01i1: was 244 .. 316
        {
          //Highlight the button to show it is touched
          scope_delete_button(1);
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
          
          //Back to inactive button
          scope_delete_button(0);
          
          //Need to see if there are items selected for delete
          if(viewselectmode)
          {
            //A select mode is active so check the list to see if there are items selected
            //This is not done in the original code. Activate the single select mode and without selecting an item press delete. The confirm menu is shown
            for(index=0,found=0;index<viewitemsonpage;index++)
            {
              //Check if the current item is selected
              if(viewitemselected[index] == VIEW_ITEM_SELECTED_DISPLAYED)
              {
                //Signal there is at least one item to delete
                found = 1;
                break;
              }
            }

            //Check if there is an item to delete
            if(found)
            {
              //Ask the user if the items should be deleted
              if(handle_confirm_delete() == VIEW_CONFIRM_DELETE_YES)
              {
                //User opted for delete so do this for the selected items
                //Start with the last item on the page to avoid problems with the file number list being modified
                for(index=viewitemsonpage-1;index>=0;index--)
                {
                  //Check if the current item is selected
                  if(viewitemselected[index] == VIEW_ITEM_SELECTED_DISPLAYED)
                  {
                    //Set the current index for this file
                    viewcurrentindex = index + (viewpage * VIEW_ITEMS_PER_PAGE);

                    //Remove the current item from the thumbnails and delete the item from disk
                    scope_remove_item_from_thumbnails(1);
                  }
                }

                //Save the thumbnail file
                scope_save_thumbnail_file();

                //Clear the select flags
                memset(viewitemselected, VIEW_ITEM_NOT_SELECTED, VIEW_ITEMS_PER_PAGE);

                //Clear the select state and the button highlights
                viewselectmode = VIEW_SELECT_NONE;
                scope_select_all_button(0);
                scope_select_button(0);

                //Redisplay the thumbnails
                scope_initialize_and_display_thumbnails();
                scope_name_button(0); scope_export_button(0);     //v1.01i1
              }
            }
          }
        }
        //Else check if the page up button is touched
        else if((ytouch >= 357) && (ytouch <= 414))     //v1.01i1: was 324 .. 396
        {
          //Highlight the button to show it is touched
          scope_page_up_button(1);
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
          
          //Back to inactive button
          scope_page_up_button(0);
          
          //Check if there is a previous page
          if(viewpage > 0)
          {
            //Clear the select mode
            viewselectmode = 0;

            //Deselect the possibly highlighted buttons
            scope_select_all_button(0);
            scope_select_button(0);

            //Clear the item selected flags
            memset(viewitemselected, 0, VIEW_ITEMS_PER_PAGE);

            //Select the previous page
            viewpage--;

            //Display the previous page of thumbnails
            scope_display_thumbnails();
            scope_name_button(0); scope_export_button(0);     //v1.01i1
          }
        }
        //Else check if the page down button is touched
        else if((ytouch >= 416) && (ytouch <= 476))     //v1.01i1: was 404 .. 476
        {
          //Highlight the button to show it is touched
          scope_page_down_button(1);
            
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
          
          //Back to inactive button
          scope_page_down_button(0);
          
          //Check if there is a next page
          if(viewpage < viewpages)
          {
            //Clear the select mode
            viewselectmode = 0;

            //Deselect the possibly highlighted buttons
            scope_select_all_button(0);
            scope_select_button(0);

            //Clear the item selected flags
            memset(viewitemselected, 0, VIEW_ITEMS_PER_PAGE);

            //Select the next page
            viewpage++;

            //Display the next page of thumbnails
            scope_display_thumbnails();
            scope_name_button(0); scope_export_button(0);     //v1.01i1
          }
        }
      }
      else
      {
        //Start with no item touched yet and check on first item
        found = 0;
        index = 0;

        //Do until found or last available item checked
        while(index < viewitemsonpage)
        {
          //Check if touch is on this item
          if((xtouch >= view_item_touch_coords[index].x1) && (xtouch <= view_item_touch_coords[index].x2) &&
             (ytouch >= view_item_touch_coords[index].y1) && (ytouch <= view_item_touch_coords[index].y2))
          {
            //Signal item found
            found = 1;

            //Quit the loop when found
            break;
          }

          //Next item
          index++;
        }

        //Need to wait for touch to release before selecting or opening the item
        tp_i2c_wait_for_touch_release();
        
        //Check if touch was on one of the available items
        if(found)
        {
          //Check if in a select mode
          if(viewselectmode)
          {
            //Yes, so toggle the select on this item
            if(viewitemselected[index] == VIEW_ITEM_SELECTED_DISPLAYED)
            {
              //If displayed make sure it gets cleared
              viewitemselected[index] = VIEW_ITEM_NOT_SELECTED_DISPLAYED;
            }
            else
            {
              //If not make sure it gets displayed
              viewitemselected[index] = VIEW_ITEM_SELECTED_NOT_DISPLAYED;
            }

            //Update the selected signs
            //Could improve on this with a single sign update function
            scope_display_selected_signs();
          scope_name_button(0); scope_export_button(0);     //v1.01i1: active by the selection
          }
          else
          {
            //Set the current index for this file
            viewcurrentindex = index + (viewpage * VIEW_ITEMS_PER_PAGE);

            //Loaded ok, so take action based on the type of the opened item
            if(VIEW_TYPE_IS_PICTURE(viewtype))
            {
              //Load the bitmap in the screen memory
              if(scope_load_bitmap_data() == VIEW_BITMAP_LOAD_OK)
              {
                //On initialization draw the bottom menu bar with a save of the background
                scope_setup_bottom_file_menu(VIEW_BOTTON_MENU_INIT);

                //Handle the touch
                handle_picture_view_touch();
              }
            }
            //v1.00v3: a saved frequency response or spectrum is shown in its own view
            else if(viewtype == VIEW_TYPE_BODE)
            {
              bode_view_file();
            }
            else if(viewtype == VIEW_TYPE_SPECTRUM)
            {
              spectrum_view_file();
            }
            else
            {
              //Try to load the trace data for the file indicated by the current index and view type
              if(scope_load_trace_data() == VIEW_TRACE_LOAD_OK)
              {
                //waveform view needs to be handled here as long as the flag is set
                while(scopesettings.waveviewmode)
                {
                  //Use the main touch handler for waveform view
                  touch_handler();

                  //Update the display as needed
                  scope_display_trace_data();

                  //Monitor the battery status
                  battery_check_status();
                }
              }
            }

            //Display the file actions menu on the right side of the screen
            scope_setup_right_file_menu();

            //Display the available thumbnails for the current view type
            scope_initialize_and_display_thumbnails();
          }
        }
      }
    }

    //Need to wait for touch to release before checking again
    tp_i2c_wait_for_touch_release();
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void handle_picture_view_touch(void)
{
  //Stay in this mode as long as the return is not touched
  while(1)
  {
    //Read the touch panel status
    tp_i2c_read_status();

    //Check if the panel is touched
    if(havetouch)
    {
      //Check if bottom view menu is shown
      if(viewbottommenustate & VIEW_BOTTON_MENU_SHOW)
      {
        //Check if touch outside of the menu bar
        if(ytouch < 420)
        {
          //Wait until touch is released before taking action
          tp_i2c_wait_for_touch_release();
          
          //Toggle the menu visibility
          viewbottommenustate ^= VIEW_BOTTON_MENU_SHOW;

          //Update accordingly
          scope_setup_bottom_file_menu(viewbottommenustate);
        }
        else
        {
          //Check if in return button region
          if((xtouch > 20) && (xtouch < 140))     //v1.01i1: 5 buttons, was 40 .. 160
          {
            //Highlight the button
            scope_bmp_return_button(1);
            
            //Wait until touch is released before taking action
            tp_i2c_wait_for_touch_release();

            //Back to inactive state
            scope_bmp_return_button(0);
            
            //Clear the menu state. This is needed for the emulator
            viewbottommenustate = VIEW_BOTTON_MENU_HIDE;
            
            //Just return
            return;
          }
          //Check if in delete button region
          else if((xtouch > 175) && (xtouch < 295))     //v1.01i1: was 240 .. 360
          {
            //Highlight the button
            scope_bmp_delete_button(1);
            
            //Wait until touch is released before taking action
            tp_i2c_wait_for_touch_release();

            //Back to inactive state
            scope_bmp_delete_button(0);
            
            //Ask user for confirmation of the delete
            if(handle_confirm_delete() == VIEW_CONFIRM_DELETE_YES)
            {
              //Need to remove this item from the thumbnails
              scope_remove_item_from_thumbnails(1);

              //save the thumbnails file
              scope_save_thumbnail_file();

              //No more items available then return
              if(viewavailableitems == 0)
              {
                return;
              }

              //Then need to see if there is a next image to display or the previous one needs to be used
              if(viewcurrentindex >= viewavailableitems)
              {
                //Use the last available one
                //Index starts on zero, available items on 1
                viewcurrentindex = viewavailableitems - 1;
              }

              //Display the new picture item
              if(scope_display_picture_item() == VIEW_BITMAP_LOAD_ERROR)
              {
                //On error return to main view
                return;
              }
            }
          }
          //Check if in previous item button region
          else if((xtouch > 330) && (xtouch < 450))     //v1.01i1: was 440 .. 560
          {
            //Highlight the button
            scope_bmp_previous_button(1);
            
            //Wait until touch is released before taking action
            tp_i2c_wait_for_touch_release();

            //Back to inactive state
            scope_bmp_previous_button(0);
            
            //Check if not on first item
            if(viewcurrentindex > 0)
            {
              //Select the previous one
              viewcurrentindex--;

              //Display the new picture item
              if(scope_display_picture_item() == VIEW_BITMAP_LOAD_ERROR)
              {
                //On error return to main view
                return;
              }
            }
          }
          //v1.01i1: Name of the shown picture
          else if((xtouch > 640) && (xtouch < 760))
          {
            scope_bmp_name_button(1);
            tp_i2c_wait_for_touch_release();
            scope_bmp_name_button(0);

            scope_name_edit(viewtype, viewfilenumberdata[viewcurrentindex]);

            //The bar with the new name
            scope_setup_bottom_file_menu(VIEW_BOTTON_MENU_SHOW);
          }
          //Check if in next item button region
          else if((xtouch > 485) && (xtouch < 605))     //v1.01i1: was 640 .. 760
          {
            //Highlight the button
            scope_bmp_next_button(1);
            
            //Wait until touch is released before taking action
            tp_i2c_wait_for_touch_release();

            //Back to inactive state
            scope_bmp_next_button(0);
            
            //Check if not on last item
            //Index starts on zero, available items on 1
            if(viewcurrentindex < (viewavailableitems - 1))
            {
              //Select the next one
              viewcurrentindex++;

              //Display the new picture item
              if(scope_display_picture_item() == VIEW_BITMAP_LOAD_ERROR)
              {
                //On error return to main view
                return;
              }
            }
          }
        }
      }
      else
      {
        //If not shown, show it again
        scope_setup_bottom_file_menu(VIEW_BOTTON_MENU_SHOW);
      }
    }

    //Need to wait for touch to release before checking again
    tp_i2c_wait_for_touch_release();
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------

#if 0 //v1.01f3: the diagnostics with tabs (below)
void handle_diagnostic_view_touch(void)
{
  //uint8 tmp;                            //for diagnostic menu
  //volatile uint8 *ptr = STARTUP_CONFIG_ADDRESS; //for diagnostic menu uint32 *ptr
  //boot_menu_start = ptr[0] & 0x07;      //choice 1 for fnirsi firmware, 0 for peco firmware, 2 for FEL mode, 4 view choice menu

  //Stay in this mode as long as the return is not touched
  while(1)
  {
    //Read the touch panel status
    tp_i2c_read_status();

    //Check if the panel is touched
    if(havetouch)
    {
      //scope_test_TP();
      //Check if touch button DEFAULT
      if((xtouch >= 40) && (xtouch <= 90) && (ytouch >= 420) && (ytouch <= 460))//x110-160 370 420 420 460
        {
          //Highlight the button DEFAULT
          scope_restore_button(30, 410, 1);//x50//x100 360 410//550 360  //460 410
          
          //Load a default configuration
          scope_reset_config_data();
          //scope_save_config_data();
        
          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
        
          //Go diagnostic info
          scope_open_diagnostic_view();//scope_diagnostic_screen();
        
          //Display the text with font 3 and the red color
          display_set_fg_color(ORANGE_COLOR);
          display_set_font(&font_3);
  
          //display_text(435, 414, "Reset calibration values !!!");
          //display_text(75, 390, "Please run BASE CALIBRATION !!!"); //335 390
          display_text(85, 355, "Settings set do default !!!"); //x90 335 
        }        
      //Check if touch button RESTORE
        else if((xtouch >= 140) && (xtouch <= 190) && (ytouch >= 420) && (ytouch <= 460))//x110-160 370 420 420 460
        {
          //Highlight the button RESTORE
          scope_restore_button(130, 410, 1);//x100 360 410//550 360  //460 410
        
          reload_cal_data = 1;
          //Set stored input calibration values   
          scope_load_input_calibration_data();
          reload_cal_data = 0;
        
          //Cancel to Input calibration
          calibrationfail = 0;

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
        
          //Go diagnostic info
          scope_open_diagnostic_view();//scope_diagnostic_screen();
        
          //Display the text with font 3 and the red color
          display_set_fg_color(RED_COLOR);
          display_set_font(&font_3);
  
          //display_text(435, 414, "Reset calibration values !!!");
          display_text(60, 355, "Please run BASE CALIBRATION !!!"); //x75 335 390 
        }
        //Check if touch button RESET
        else if((xtouch >= 240) && (xtouch <= 290) && (ytouch >= 420) && (ytouch <= 460))//x210-260 470 520 420 460
        {
          //Highlight the button RESET
          scope_reset_button(230, 410, 1);//x200 460 410//550 360  //460 410
        
          //Set default channel calibration values   
          //Set default channel Input calibration values
          for(uint8 index=0;index<7;index++)
            {
                //Set default Input calibration values
                scopesettings.channel1.input_calibration[index] = signal_adjusters[index];
                scopesettings.channel2.input_calibration[index] = signal_adjusters[index];
           
                //Set FPGA center level
                scopesettings.channel1.dc_calibration_offset[index] = 860;
                scopesettings.channel2.dc_calibration_offset[index] = 860;
            }
          
          //Set default ADC compensation values
          scopesettings.channel1.adc1compensation = 0;
          scopesettings.channel1.adc2compensation = 0;
          scopesettings.channel2.adc1compensation = 0;
          scopesettings.channel2.adc2compensation = 0; 

          //v1.01d3: and no ADC core calibration (written to sector 708 with the next calibration save)
          acal.valid = 0;
          acal.serial++;
          acal_invalidate_tables();
        
          //Set default DC shift values  
          scopesettings.channel1.dc_shift_center  = 112;
          scopesettings.channel1.dc_shift_size    = 220;
          scopesettings.channel1.dc_shift_value   = 385;
    
          scopesettings.channel2.dc_shift_center  = 112;
          scopesettings.channel2.dc_shift_size    = 220;
          scopesettings.channel2.dc_shift_value   = 385;
        
          //Ready to Input calibration
          calibrationfail = 1;

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
        
          //Go diagnostic info
          scope_open_diagnostic_view();//scope_diagnostic_screen();
        }
      /*
        //Check if touch button NEWAUTOSETUP
        //else if((ytouch >= 164) && (ytouch <= 221))
        else if((xtouch >= 328) && (xtouch <= 378) && (ytouch >= 30) && (ytouch <= 60))//588 638 30 60
        {
        //Toggle the new_autosetup
        scopesettings.new_autosetup ^= 1;
          
        //Show the state (autosetup button mode)
        // scope_display_slide_button(588, 40, scopesettings.new_autosetup, GREEN_COLOR);//600 400
          
        //Go diagnostic info
        scope_open_diagnostic_view();//scope_diagnostic_screen();
          
        //Wait until touch is released
        tp_i2c_wait_for_touch_release();
        }
        //Check if touch button DC shift calibration
        //else if((ytouch >= 223) && (ytouch <= 280))
        else if((xtouch >= 328) && (xtouch <= 378) && (ytouch >= 70) && (ytouch <= 100))//588 638 70 100
        {    
        //Toggle the shift_cal
        dc_shift_cal ^= 1;
          
        //Go diagnostic info
        scope_open_diagnostic_view();//scope_diagnostic_screen();
            
        //Wait until touch is released
        tp_i2c_wait_for_touch_release(); 
        }
        //Check if touch button Boot menu
        //else if((ytouch >= 282) && (ytouch <= 339))
        else if((xtouch >= 328) && (xtouch <= 378) && (ytouch >= 110) && (ytouch <= 140))//588 638 110 140
        {
        //Toggle the Boot_menu
        tmp = (boot_menu_start & 0x04)>>2;
        tmp ^= 1;
        boot_menu_start &= 0x03;
        boot_menu_start |= tmp<<2;
            
        //Go diagnostic info
        scope_open_diagnostic_view();//scope_diagnostic_screen();
            
        //Wait until touch is released
        tp_i2c_wait_for_touch_release(); 
        }   
        
        //Check if touch button Default start
        //else if((ytouch >= 341) && (ytouch <= 398))
        else if((xtouch >= 328) && (xtouch <= 378) && (ytouch >= 150) && (ytouch <= 180))
        {    
          
        //Highlight the button Default start
        scope_boot_button(328, 160); //588 160 1
        
        //Toggle the Default start
        tmp = (boot_menu_start & 0x03);
        if (tmp < 2) tmp++; else tmp = 0;  
        boot_menu_start &= 0x04;
        boot_menu_start |= tmp;
               
        //Go diagnostic info
        scope_open_diagnostic_view();//scope_diagnostic_screen();
            
        //Wait until touch is released
        tp_i2c_wait_for_touch_release(); 
        } 
        //Check if touch button lock cursors
        else if((xtouch >= 328) && (xtouch <= 378) && (ytouch >= 190) && (ytouch <= 220))//588 638 70 100
        {    
        //Toggle the lock cursors
        scopesettings.lockcursors ^= 1;
                  
        //Go diagnostic info
        scope_open_diagnostic_view();//scope_diagnostic_screen();
            
        //Wait until touch is released
        tp_i2c_wait_for_touch_release(); 
        }
      */
      //**--------------------------------------------------------
      //Check if touch EXIT button
      else if((xtouch >= 730) && (xtouch <= 780) && (ytouch >= 430) && (ytouch <= 460))   //700 410 //752 440
        {
            //Button for EXIT
            scope_exit_button(710, 410, 1);
            //Touched the text field so wait until touch is released and then quit
            tp_i2c_wait_for_touch_release();

            break;
        }
        
    }

    //Need to wait for touch to release before checking again
    tp_i2c_wait_for_touch_release();
  } //end while
  
  //------------- save settings diagnostic menu ------------------------
  //if(boot_menu_start == 1) boot_menu_start = 0x05;              //fnirsi firmware always with boot menu
  //ptr[0] = boot_menu_start;
  //SAVE the display configuration sector from DRAM to SDcart   //save boot menu and default start
  //sd_card_write(DISPLAY_CONFIG_SECTOR, 1, (uint8 *)0x81BFFC00);
        //-------------------------------------
}
#endif

//v1.01f4: restart of the whole device by the watchdog (as the updater's EXIT, v0.02w: WDOG_CFG 1 = whole system,
//WDOG_MODE bit 0 on with the 0.5 s interval, WDOG_CTRL key 0xA57 and restart); the settings saved as at power off
static void diag_reboot(void)
{
  scope_save_configuration_on_power_off();

  *WDOG_CFG_REG  = 1;
  *WDOG_MODE_REG = (0 << 4) | 1;
  *WDOG_CTRL_REG = (0xA57 << 1) | 1;

  timer0_delay(2000);

  //Still here: the watchdog did not reset
  *WDOG_MODE_REG = 0;
  scope_diag_message("Reboot did not work: switch off and on", RED_COLOR);
}

//v1.01f3: the diagnostics as a page with tabs (as Settings): a tab drawn as a whole page off screen and copied over the
//screen at once (scope_diag_draw), Close leaves (the caller puts the screen back). Calibration tab: DEFAULT / RESTORE /
//RESET as before; FPGA tab: Test runs the ADC check and the logger self-test again.
//v1.01m4: switch between the diagnostics and the settings page without the scope screen in between. The page opened
//by the switch button runs inside the first one (at most 2 deep): its switch button just closes it (back to the first
//one), its Close closes both (page_close_all). The scope screen to go back to: the diagnostics' caller keeps it in
//displaybuffer2, the settings keep it in displaybuffer4 (opened from the diagnostics: copied from displaybuffer2).
static uint8 page_in_diag     = 0;
static uint8 page_in_settings = 0;
static uint8 page_close_all   = 0;

void handle_diagnostic_view_touch(void)
{
  static int tab = DIAG_TAB_ADC;
  int t, b, leave = 0;     //v1.01m4: leave = the switch button closes this page (back to the settings)

  page_in_diag = 1;     //v1.01m4

  scope_diag_enter();
  scope_diag_draw(tab);
  tp_i2c_wait_for_touch_release();

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
      continue;

    display_set_screen_buffer((uint16 *)maindisplaybuffer);

    t = scope_diag_tab_at(xtouch, ytouch);

    //Close
    if(t == DIAG_TABS)
    {
      tp_i2c_wait_for_touch_release();

      //v1.01m4: opened from the settings: Close closes the settings too
      if(page_in_settings)
        page_close_all = 1;

      break;
    }

    //Another tab
    if(t >= 0)
    {
      //v1.01h5: the SD & system tab held for 1.5 s opens the hidden game Brick Bounce
      if(t == DIAG_TAB_SYS)
      {
        uint32 t0 = timer0_get_ticks();

        while(havetouch && ((timer0_get_ticks() - t0) < 1500))
          tp_i2c_read_status();

        if(havetouch)
        {
          scope_brick_bounce();
          tab = t;
          scope_diag_message(0, 0);
          scope_diag_draw(tab);
          tp_i2c_wait_for_touch_release();
          continue;
        }
      }

      tp_i2c_wait_for_touch_release();

      if(t != tab)
      {
        tab = t;
        scope_diag_message(0, 0);
        scope_diag_draw(tab);
      }

      continue;
    }

    //v1.01f4: dragging the lines of \cal_log.txt scrolls them (a line per 15 px, finger down = older lines)
    if(scope_diag_log_hit(tab, xtouch, ytouch))
    {
      int y0 = ytouch, top0 = scope_diag_log_top();

      while(havetouch)
      {
        scope_diag_log_set_top(top0 - (((int)ytouch - y0) / 15));
        tp_i2c_read_status();
      }

      continue;
    }

    b = scope_diag_button_at(tab, xtouch, ytouch);

    if(b == 0)
    {
      tp_i2c_wait_for_touch_release();
      continue;
    }

    //v1.01f4: up / down one page of the log, only the lines redrawn
    if((b == DIAG_BTN_UP) || (b == DIAG_BTN_DOWN))
    {
      scope_diag_button(tab, b, 1);
      scope_diag_log_set_top(scope_diag_log_top() + ((b == DIAG_BTN_UP) ? -21 : 21));
      tp_i2c_wait_for_touch_release();
      scope_diag_button(tab, b, 0);
      continue;
    }

    //The button highlighted while touched
    scope_diag_button(tab, b, 1);
    tp_i2c_wait_for_touch_release();

    switch(b)
    {
      case DIAG_BTN_DEFAULT:
        //Load a default configuration
        scope_reset_config_data();
        scope_diag_message("Settings set to default !!!", ORANGE_COLOR);
        break;

      case DIAG_BTN_RESTORE:
        //Set stored input calibration values
        reload_cal_data = 1;
        scope_load_input_calibration_data();
        reload_cal_data = 0;

        //Cancel to Input calibration
        calibrationfail = 0;
        scope_diag_message("Please run BASE CALIBRATION !!!", RED_COLOR);
        break;

      case DIAG_BTN_RESET:
      {
        uint8 index;

        //Set default channel Input calibration values and the FPGA center level
        for(index=0;index<7;index++)
        {
          scopesettings.channel1.input_calibration[index] = signal_adjusters[index];
          scopesettings.channel2.input_calibration[index] = signal_adjusters[index];

          scopesettings.channel1.dc_calibration_offset[index] = 860;
          scopesettings.channel2.dc_calibration_offset[index] = 860;
        }

        //Set default ADC compensation values
        scopesettings.channel1.adc1compensation = 0;
        scopesettings.channel1.adc2compensation = 0;
        scopesettings.channel2.adc1compensation = 0;
        scopesettings.channel2.adc2compensation = 0;

        //No ADC core calibration (written to sector 708 with the next calibration save)
        acal.valid = 0;
        acal.serial++;
        acal_invalidate_tables();

        //Default DC shift values (the fallback without the per-range steps): centre 174 as the load default
        scopesettings.channel1.dc_shift_center  = 174;
        scopesettings.channel1.dc_shift_size    = 220;
        scopesettings.channel1.dc_shift_value   = 385;

        scopesettings.channel2.dc_shift_center  = 174;
        scopesettings.channel2.dc_shift_size    = 220;
        scopesettings.channel2.dc_shift_value   = 385;

        //Ready to Input calibration
        calibrationfail = 1;
        scope_diag_message("Calibration values reset, run BASE CALIBRATION", RED_COLOR);
        break;
      }

      case DIAG_BTN_TEST:
        scope_diag_test();
        break;

#if 0 //v1.01m0: FPGA bus CLK levels and Clear
      //v1.01l9 (TEMPORARY): FPGA bus test switches, Clear, Log
      case DIAG_BTN_FGAP:
      case DIAG_BTN_FDIV:
      case DIAG_BTN_FBUS:
      case DIAG_BTN_FCLR:
      case DIAG_BTN_FLOG:
        scope_diag_fpga_bus(b);
        break;
#endif
      //v1.01m0: FPGA bus CLK levels, Clear of the ADC check counter
      case DIAG_BTN_FCLK:
      case DIAG_BTN_FCLK + 1:
      case DIAG_BTN_FCLK + 2:
      case DIAG_BTN_FCLK + 3:
      case DIAG_BTN_FCLR:
        scope_diag_fpga_bus(b);
        break;

      //v1.01m4: Settings: opened from the settings = back to them; else the settings page inside this one
      case DIAG_BTN_SETTINGS:
        scope_diag_button(tab, b, 0);

        if(page_in_settings)
        {
          leave = 1;
          break;
        }

        handle_settings_page();

        if(page_close_all)
        {
          //The final scope screen (with its top bar) is on the screen now: it is what the caller puts back
          display_set_destination_buffer(displaybuffer2);
          display_copy_rect_from_screen(0, 0, 800, 480);
          leave = 1;
        }
        break;

      //v1.01m1: SD card test, CPU / MMU cache benchmark (results on the SD & system tab and in \cal_log.txt)
      case DIAG_BTN_SDTEST:
        scope_diag_button(tab, b, 0);
        scope_diag_sd_test();
        break;

      case DIAG_BTN_BENCH:
        scope_diag_bench();
        break;

      //v1.01g3: the Log / Comm row in the generator's source list (saved with the settings)
      case DIAG_BTN_GENLOG:
        gen_log_menu_toggle();
        scope_diag_message(gen_log_menu_on() ? "Generator Log / Comm: ON (last row of the source list)" : "Generator Log / Comm: OFF", gen_log_menu_on() ? GREEN_COLOR : ORANGE_COLOR);
        break;

      //v1.01f4: Clear log (renamed to \cal_log_old_xxx.txt after Yes), Reboot (after Yes, the settings saved first)
      case DIAG_BTN_CLEAR:
        scope_diag_clear_log();
        break;

      case DIAG_BTN_REBOOT:
        scope_diag_button(tab, b, 0);
        settings_confirm_frame = RED_COLOR;

        if(settings_confirm("Restart the scope?", "The settings are saved first.", ""))
          diag_reboot();
        break;

      default:
        break;
    }

    //v1.01m4: back to the settings / everything closed
    if(leave)
      break;

    //The page with the new values
    scope_diag_draw(tab);
  }

  scope_diag_message(0, 0);

  //v1.01m4
  page_in_diag = 0;

  if(!page_in_settings)
    page_close_all = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------

int32 handle_confirm_delete(void)
{
  int32 choice = 0;

  //Save the screen rectangle where the menu will be displayed
  display_copy_rect_from_screen(310, 192, 180, 96);

  //display the confirm delete menu
  //Draw the background in gray
  display_set_fg_color(0x00202020);
  display_fill_rounded_rect(310, 192, 179, 95, 3);//180 96

  //Draw the border in a lighter gray
  display_set_fg_color(LIGHTGREY_COLOR);
  display_draw_rounded_rect(310, 192, 179, 95, 3);//180 96

  //Draw the buttons
  display_fill_rounded_rect(320, 228, 74, 50, 2);
  display_fill_rounded_rect(405, 228, 74, 50, 2);

  //White color for text and use font_3
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_3);
  display_text(340, 204, "Confirm to delete?");//204
  display_text(348, 245, "NO");//246
  display_text(431, 245, "YES");//246

  //wait for touch
  while(1)
  {
    //Read the touch panel status
    tp_i2c_read_status();

    //Check if the panel is touched
    if(havetouch)
    {
      //Check if touch is on "NO"
      if((xtouch >= 324) && (xtouch <= 390) && (ytouch >= 230) && (ytouch <= 276))
      {
        //Highlight the button
        display_set_fg_color(ITEM_ACTIVE_COLOR);
        display_fill_rounded_rect(320, 228, 74, 50, 2);
        
        //With the text in black
        display_set_fg_color(BLACK_COLOR);
        display_text(348, 246, "NO");
        
        //Set the chosen option
        choice = VIEW_CONFIRM_DELETE_NO;

        //Done so quit the loop
        break;
      }
      //Else check if touch on "YES"
      else if((xtouch >= 409) && (xtouch <= 475) && (ytouch >= 230) && (ytouch <= 276))
      {
        //Highlight the button
        display_set_fg_color(ITEM_ACTIVE_COLOR);
        display_fill_rounded_rect(405, 228, 74, 50, 2);
        
        //With the text in black
        display_set_fg_color(BLACK_COLOR);
        display_text(431, 246, "YES");
        
        //Set the chosen option
        choice = VIEW_CONFIRM_DELETE_YES;

        //Done so quit the loop
        break;
      }

      //Need to wait for touch to release before checking again
      tp_i2c_wait_for_touch_release();
    }
  }

  //Need to wait for touch to release before returning
  tp_i2c_wait_for_touch_release();

  //Restore the original screen
  display_copy_rect_to_screen(310, 192, 180, 96);

  //return the choice
  return(choice);
}

//----------------------------------------------------------------------------------------------------------------------------------

void close_open_menus(uint32 closemain)
{
  //uint8 tmp;                            //for diagnostic menu
  volatile uint8 *ptr = STARTUP_CONFIG_ADDRESS; //for diagnostic menu
  //boot_menu_start = ptr[0] & 0x07;      //choice 1 for fnirsi firmware, 0 for peco firmware, 2 for FEL mode, 4 view choice menu
  
  //Only one of these menu's will be opened at any time

  //Check if the screen brightness slider is open
  if(screenbrightnessopen)
  {
    //Set the button inactive
    scope_system_settings_screen_brightness_item(0);

    //Restore the screen under the screen brightness slider
    display_set_source_buffer(displaybuffer3);
    display_copy_rect_to_screen(S_BRIGHTNESS_MENU_XPOS, S_BRIGHTNESS_MENU_YPOS, S_BRIGHTNESS_MENU_WIDTH, S_BRIGHTNESS_MENU_HEIGHT);

    //Signal it is closed
    screenbrightnessopen = 0;
  }
  //Check if the grid brightness slider is open
  else if(gridbrightnessopen)
  {
    //Set the button inactive
    scope_system_settings_grid_brightness_item(0);

    //Restore the screen under the grid brightness slider
    display_set_source_buffer(displaybuffer3);
    display_copy_rect_to_screen(G_BRIGHTNESS_MENU_XPOS, G_BRIGHTNESS_MENU_YPOS, G_BRIGHTNESS_MENU_WIDTH, G_BRIGHTNESS_MENU_HEIGHT);

    //Signal it is closed
    gridbrightnessopen = 0;
  }
  //Check if the other settings menu is open
  else if(othersettingsopen)
  {
    //Set the button inactive
    scope_system_settings_other_settings_item(0);
    //scope_system_settings_RTC_settings_item(0);

    //Restore the screen under the other_settings_menu
    display_set_source_buffer(displaybuffer3);
    display_copy_rect_to_screen(OTHER_MENU_XPOS, OTHER_MENU_YPOS, OTHER_MENU_WIDTH, OTHER_MENU_HEIGHT);
    
    //----------------------------------- save BOOT settings  ------------------------------------------
    //v1.00s5: in scope_save_boot_settings (also used by the settings page)
    scope_save_boot_settings();
    (void)ptr;
    //---------------------------------------------------------------------------------------------------
   
    //Signal it is closed
    othersettingsopen = 0;
  }
  //Check if the calibration text is open
  else if(calibrationopen)
  {
    //Set the button inactive
    scope_system_settings_calibration_item(0);

    //Restore the screen under the calibration text
    display_set_source_buffer(displaybuffer3);
    display_copy_rect_to_screen(CALIBRATION_MENU_XPOS, CALIBRATION_MENU_YPOS, CALIBRATION_MENU_WIDTH, CALIBRATION_MENU_HEIGHT);

    //Signal it is closed
    calibrationopen = 0;
  }
  //Check if the RTC settings menu is open
  else if(RTCsettingsopen)
  {
    //Set the button inactive
    scope_system_settings_RTC_settings_item(0);

    //Restore the screen under the RTC_settings_menu
    display_set_source_buffer(displaybuffer3);
    display_copy_rect_to_screen(RTC_MENU_XPOS, RTC_MENU_YPOS, RTC_MENU_WIDTH, RTC_MENU_HEIGHT);    //? display_draw_rect(395, 106, 200, 353)
   
    //Signal it is closed
    RTCsettingsopen = 0;
  }

  //Check if system settings menu has been opened and needs to be closed
  if(closemain && systemsettingsmenuopen)
  {
    //Restore the screen under the system settings menu when done
    display_set_source_buffer(displaybuffer2);
    display_copy_rect_to_screen(SYSTEM_MENU_XPOS, SYSTEM_MENU_YPOS, SYSTEM_MENU_WIDTH, SYSTEM_MENU_HEIGHT);//353

    //Clear the flag so it will be opened next time
    systemsettingsmenuopen = 0;
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void close_open_channel_menus(PCHANNELSETTINGS settings, uint32 closemain)
{
  //Only one of these menu's will be opened at any time

  //Check if the ref menu is open
  if(refmenuopen)
  {
    //Set the button inactive
    scope_channel_ref_menu_item(settings, 0);

    //Restore the screen under the ref menu
    display_set_source_buffer(displaybuffer2);
    display_copy_rect_to_screen(settings->menuxpos + CH_REF_MENU_XPOS, CH_REF_MENU_YPOS, CH_REF_MENU_WIDTH, CH_REF_MENU_HEIGHT);

    //Signal it is closed
    refmenuopen = 0;
  }
  //Check if the math menu is open
  else if(mathmenuopen)
  {
    //Set the button inactive
    scope_channel_math_menu_item(settings, 0);

    //Restore the screen under the math menu
    display_set_source_buffer(displaybuffer2);
    display_copy_rect_to_screen(settings->menuxpos + CH_MATH_MENU_XPOS, CH_MATH_MENU_YPOS, CH_MATH_MENU_WIDTH, CH_MATH_MENU_HEIGHT);

    //Signal it is closed
    mathmenuopen = 0;
  }

  //Check if channel settings menu has been opened and needs to be closed
  if(closemain && channelmenuopen)
  {
    //Restore the screen under the channel settings menu when done
    display_set_source_buffer(displaybuffer1);
    display_copy_rect_to_screen(settings->menuxpos, CH_MENU_YPOS, CH_MENU_WIDTH, CH_MENU_HEIGHT);//353

    //Clear the flag so it will be opened next time
    channelmenuopen = 0;
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void close_open_trigger_menus( uint32 closemain)
{
  //Check if the keyboard menu is open
  if(holdoffmenuopen)
  {
    //Set the button inactive
    //scope_channel_ref_menu_item(settings, 0);

    //Restore the screen under the keyboard menu
    display_set_source_buffer(displaybuffer2);
    display_copy_rect_to_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

    //Signal it is closed
    holdoffmenuopen = 0;
  }

  //Check if trigger menu has been opened and needs to be closed
  if(closemain && triggermenuopen)
  {
    //Restore the screen under the trigger menu when done
    display_set_source_buffer(displaybuffer1);
    display_copy_rect_to_screen(TRIGGER_MENU_XPOS, TRIGGER_MENU_YPOS, TRIGGER_MENU_WIDTH, TRIGGER_MENU_HEIGHT);//353

    //Clear the flag so it will be opened next time
    triggermenuopen = 0;
    
    //set other values and clear view area
    //scope_preset_values(); 
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
void close_open_gen_menus( uint32 closemain)
{
  //Check if the keyboard menu is open
  if(freqmenuopen)
  {
    //Set the button inactive
    //scope_channel_ref_menu_item(settings, 0);

    //Restore the screen under the keyboard menu
    display_set_source_buffer(displaybuffer2);
    display_copy_rect_to_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

    //Signal it is closed
    freqmenuopen = 0;
  }
    //Check if the keyboard menu is open
    else if(dutymenuopen)
  {
    //Set the button inactive
    //scope_channel_ref_menu_item(settings, 0);

    //Restore the screen under the keyboard menu
    display_set_source_buffer(displaybuffer2);
    display_copy_rect_to_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

    //Signal it is closed
    dutymenuopen = 0;
  }
    else if(amplmenuopen)
  {
    //Set the button inactive
    //scope_channel_ref_menu_item(settings, 0);

    //Restore the screen under the keyboard menu
    display_set_source_buffer(displaybuffer2);
    display_copy_rect_to_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

    //Signal it is closed
    amplmenuopen = 0;
  }
    else if(offsetmenuopen)
  {
    //Set the button inactive
    //scope_channel_ref_menu_item(settings, 0);

    //Restore the screen under the keyboard menu
    display_set_source_buffer(displaybuffer2);
    display_copy_rect_to_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

    //Signal it is closed
    offsetmenuopen = 0;
  }
    else if(phasemenuopen)
  {
    //Set the button inactive
    //scope_channel_ref_menu_item(settings, 0);

    //Restore the screen under the keyboard menu
    display_set_source_buffer(displaybuffer2);
    display_copy_rect_to_screen(KEY_MENU_XPOS, KEY_MENU_YPOS, KEY_MENU_WIDTH, KEY_MENU_HEIGHT);

    //Signal it is closed
    phasemenuopen = 0;
  }

  //Check if generator menu has been opened and needs to be closed
  if(closemain && genmenuopen)
  {
    //Restore the screen under the generator menu when done
    display_set_source_buffer(displaybuffer1);
    display_copy_rect_to_screen(GEN_MENU_XPOS, GEN_MENU_YPOS, GEN_MENU_WIDTH, GEN_MENU_HEIGHT);//353

    //Clear the flag so it will be opened next time
    genmenuopen = 0;
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------------------

void move_trigger_point_position(void)
{
  int32 diff = xtouch - previousxtouch;
  
  if(scopesettings.movespeed) diff /= 5;

  // Vypočítame novú pozíciu bez ohľadu na limity (zatiaľ)
  scopesettings.triggerhorizontalposition = (int32)previous_trigger_point_position + diff;

  // TU zavoláme spoločnú logiku limitov
  check_trigger_visual_limits();

  // Aktualizácia pomocných premenných pre ďalší cyklus touch
  previousxtouch = xtouch;
  previous_trigger_point_position = scopesettings.triggerhorizontalposition;

  // Tvoje pôvodné podmienky pre Long Mode
  if((!scopesettings.waveviewmode) && scopesettings.long_mode && scopesettings.triggermode) 
  {
      scope_preset_values();  
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void check_trigger_visual_limits(void)
{
  int32 position = scopesettings.triggerhorizontalposition;
  
  // Dynamic limits (always up to date according to zoom and totalsamples)
  int32 positionlimitH = (int32)(fpgasettings.settriggerpoint * disp_xpos_per_sample);
  
  int32 samples_after_trigger = fpgasettings.totalsamples - fpgasettings.settriggerpoint;
  int32 positionlimitL = 725 - (int32)(samples_after_trigger * disp_xpos_per_sample);

  //v1.00w1: record shorter than the screen (big time/div with the sample rate kept, e.g. in STOP): the limits above
  //contradict each other (L > H). Then the record may move only so far that it stays completely on the screen:
  //record start (sample 0) not left of x = 3, record end not right of x = 727.
  if(((double)fpgasettings.totalsamples * disp_xpos_per_sample) <= 724.0)
  {
    positionlimitL = 3 + (int32)(fpgasettings.settriggerpoint * disp_xpos_per_sample);
    positionlimitH = 727 - (int32)(samples_after_trigger * disp_xpos_per_sample);

    if(positionlimitH < positionlimitL)
      positionlimitH = positionlimitL;
  }

  // Application of limits
  if(position > positionlimitH) position = positionlimitH;
  if(position < positionlimitL) position = positionlimitL;
  
  // Saving the adjusted value
  scopesettings.triggerhorizontalposition = position;
}

//******************************************************************************
/*
void change_channel_1_HW_offset(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with based on the display mode
  if(scopesettings.xymodedisplay == 0)
  {
    //For normal display use y displacement
    diff = ytouch - previousytouch;
  }
  else
  {
    //For x-y mode display use x displacement
    diff = previousxtouch - xtouch;
  }

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_channel_1_offset - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.channel1.traceposition = position;

  //Write it to the FPGA
  fpga_set_channel_offset(&scopesettings.channel1);
}
*/
//**************************************************************************************
//-----------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------

void change_channel_1_offset(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with based on the display mode
  if(scopesettings.xymodedisplay == 0)
  {
    //For normal display use y displacement
    diff = ytouch - previousytouch;
  }
  else
  {
    //For x-y mode display use x displacement
    diff = previousxtouch - xtouch;
  }

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_channel_1_offset - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }
    //position = 396-position;//add********
  //Update the current position
  scopesettings.channel1.traceposition = position;
  
  //Write it to the FPGA
  fpga_set_channel_offset(&scopesettings.channel1); 
  
  //Skope mode & long time base - set other values and clear view area
  if((!scopesettings.waveviewmode) && scopesettings.long_mode) scope_preset_values();
}

//----------------------------------------------------------------------------------------------------------------------------------

void change_channel_2_offset(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_channel_2_offset - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.channel2.traceposition = position;

  //Write it to the FPGA
  fpga_set_channel_offset(&scopesettings.channel2); 
  
  //Scope mode & long time base - set other values and clear view area
  if((!scopesettings.waveviewmode) && scopesettings.long_mode) scope_preset_values(); 
}

//----------------------------------------------------------------------------------------------------------------------------------

void change_trigger_level_offset(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_trigger_level_offset - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.triggerverticalposition = position;

#if 0 //v1.01k0: not when a trace is dragged together with its trigger level
  //v1.00z8: the trigger level voltage beside the pointer (hidden 1.5 s after the last change)
  scope_trigger_text_show();
#endif
  //v1.01k0: the voltage and the line only when the T pointer itself is dragged
  if((touchstate & TOUCH_STATE_MASK) == TOUCH_STATE_MOVE_TRIGGER_LEVEL)
    scope_trigger_text_show();
  
  //if(!scopesettings.long_mode || scopesettings.triggermode) scopesettings.triggerverticalposition = position;
  
  //Skope mode & long time base & no auto mode - set other values and clear view area
  if((!scopesettings.waveviewmode) && scopesettings.long_mode && scopesettings.triggermode) scope_preset_values();
  
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_left_time_cursor_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = xtouch - previousxtouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_left_time_cursor_position + diff;

  //Limit it on the trace portion of the screen and the right time cursor
  if(position < 3)
  {
    //So not below 3
    position = 3;
  }
  else if(position >= scopesettings.timecursor2position)
  {
    //And not right of the right cursor;
    position = scopesettings.timecursor2position - 1;
  }

  //Update the current position
  scopesettings.timecursor1position = position;
  
  //Skope mode & long time base - set other values and clear view area
  if((!scopesettings.waveviewmode) && scopesettings.long_mode) scope_preset_values(); 
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_right_time_cursor_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = xtouch - previousxtouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_right_time_cursor_position + diff;

  //Limit it on the trace portion of the screen and the left cursor
  if(position <= scopesettings.timecursor1position)
  {
    //So not left of the left cursor
    position = scopesettings.timecursor1position + 1;
  }
  else if(position > 726)//722
  {
    //And not beyond end of the screen;
    position = 726;//722
  }

  //Update the current position
  scopesettings.timecursor2position = position;
  
  //Skope mode & long time base - set other values and clear view area
  if((!scopesettings.waveviewmode) && scopesettings.long_mode) scope_preset_values();  
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_top_volt_cursor_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_top_volt_cursor_position + diff;//32

  //Limit it on the trace portion of the screen and not below the bottom cursor
  if(position < 49)//47  46
  {
    //So not below 47
    position = 49;//47
  }
  else if(position >= scopesettings.voltcursor2position)
  {
    //And not below the bottom cursor;
    position = scopesettings.voltcursor2position - 1;
  }

  //Update the current position
  scopesettings.voltcursor1position = position;
  
  //Skope mode & long time base - set other values and clear view area
  if((!scopesettings.waveviewmode) && scopesettings.long_mode) scope_preset_values(); 
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_bottom_volt_cursor_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_bottom_volt_cursor_position + diff;

  //Limit it on the trace portion of the screen and not above the top cursor
  if(position <= scopesettings.voltcursor1position)
  {
    //So not above the top cursor
    position = scopesettings.voltcursor1position + 1;
  }
  else if(position > 449)//447
  {
    //And not above 447;
    position = 449;
  }

  //Update the current position
  scopesettings.voltcursor2position = position;
  
  //Scope mode & long time base - set other values and clear view area
  if((!scopesettings.waveviewmode) && scopesettings.long_mode) scope_preset_values(); 
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_ref1_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_ch_ref1_position - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.ch_ref1.traceposition = position;

  //v1.00z6: the logger roll draws its record itself, so the moved REF is drawn there at once
  scope_roll_ref_moved();
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_ref2_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_ch_ref2_position - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.ch_ref2.traceposition = position;

  //v1.00z6: the logger roll draws its record itself, so the moved REF is drawn there at once
  scope_roll_ref_moved();
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_ref3_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_ch_ref3_position - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.ch_ref3.traceposition = position;

  //v1.00z6: the logger roll draws its record itself, so the moved REF is drawn there at once
  scope_roll_ref_moved();
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_ref4_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_ch_ref4_position - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.ch_ref4.traceposition = position;

  //v1.00z6: the logger roll draws its record itself, so the moved REF is drawn there at once
  scope_roll_ref_moved();
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_ref5_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_ch_ref5_position - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.ch_ref5.traceposition = position;

  //v1.00z6: the logger roll draws its record itself, so the moved REF is drawn there at once
  scope_roll_ref_moved();
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_ref6_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_ch_ref6_position - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.ch_ref6.traceposition = position;

  //v1.00z6: the logger roll draws its record itself, so the moved REF is drawn there at once
  scope_roll_ref_moved();
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_ref7_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_ch_ref7_position - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.ch_ref7.traceposition = position;

  //v1.00z6: the logger roll draws its record itself, so the moved REF is drawn there at once
  scope_roll_ref_moved();
}

//----------------------------------------------------------------------------------------------------------------------------------

void move_ref8_position(void)
{
  int32 diff;
  int32 position;

  //Calculate the distance to move the setting with
  diff = ytouch - previousytouch;

  //Make it based on move speed
  if(scopesettings.movespeed)
  {
    //For slow divide by 5
    diff /= 5;
  }

  //Calculate the new position
  position = (int32)previous_ch_ref8_position - diff;

  //Limit it on the trace portion of the screen
  if(position < 6)
  {
    //So not below 6
    position = 6;
  }
  else if(position > 396)//394
  {
    //And not above 394;
    position = 396;//394
  }

  //Update the current position
  scopesettings.ch_ref8.traceposition = position;

  //v1.00z6: the logger roll draws its record itself, so the moved REF is drawn there at once
  scope_roll_ref_moved();
}

//----------------------------------------------------------------------------------------------------------------------------------

void match_volt_per_div_settings(PCHANNELSETTINGS settings)
{
  //Check if the sample volts per division differs from the display volts per division setting
  if(settings->samplevoltperdiv != settings->displayvoltperdiv)
  {
    //Match them if so and change them in the FPGA
    settings->samplevoltperdiv = settings->displayvoltperdiv;

    //Set the volts per div for this channel
    fpga_set_channel_voltperdiv(settings);

    //Since the DC offset is influenced set that too
    fpga_set_channel_offset(settings);

    //Wait 50ms to allow the circuit to settle
    timer0_delay(50);
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void set_trigger_mode(uint32 mode)
{
  //Set the new mode
  scopesettings.triggermode = mode;

  //Set the new mode in the hardware
  fpga_set_trigger_mode();

  //v1.00x9: a new start (Auto / Single / Normal): the first trigger is not held off
  fpga_holdoff_clear_request();

  //Make sure the scope is running
  scopesettings.runstate = 1;//ok

  //Show this on the screen
  scope_run_stop_text();
  
  //Check in which state the right menu is in
  //Button back to inactive state
  if(scopesettings.rightmenustate == 0) scope_run_stop_button(0);

  //Match the volts per division settings for both channels
  //Is needed when vertical zoom has been used
  match_volt_per_div_settings(&scopesettings.channel1);
  match_volt_per_div_settings(&scopesettings.channel2);
  
  //Display this
  scope_trigger_mode_select();
  scope_trigger_settings(0);

}

//----------------------------------------------------------------------------------------------------------------------------------

void calculate_trigger_position_mem(void)
{
  // Setting a point in memory
  //if(scopesettings.trigger_position_mem == 1) fpgasettings.settriggerpoint = 500;
  //else if(scopesettings.trigger_position_mem == 2) fpgasettings.settriggerpoint = fpgasettings.totalsamples / 2;
  //else if(scopesettings.trigger_position_mem == 3) fpgasettings.settriggerpoint = fpgasettings.totalsamples - 500;
  //v1.00x9: Min and Max are the % set in Settings > Display > Trigger position (was 500 samples from either end),
  //kept 2 samples (one memory word) inside the record
  uint32 total = fpgasettings.totalsamples;
  uint32 tp;

  if(scopesettings.trigger_position_mem == 1)      tp = (total * scopesettings.trigposmin) / 100;
  else if(scopesettings.trigger_position_mem == 3) tp = (total * scopesettings.trigposmax) / 100;
  else                                             tp = total / 2;

  if(tp < 2)
    tp = 2;

  if((total > 4) && (tp > (total - 2)))
    tp = total - 2;

  fpgasettings.settriggerpoint = tp & ~1u;     //even (the FPGA takes words of two samples)

  // If you want the trigger to be in the middle after switching (if possible), set 362
  scopesettings.triggerhorizontalposition = 362;

  // We will recalculate the limits
  check_trigger_visual_limits();
}



//----------------------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00s2: record scroll box (see scope_draw_grid): the window x = 4 + first * 723 / total, width = shown samples * 723 / total

void handle_record_slider_touch(void)
{
  int32 total = (int32)fpgasettings.totalsamples;
  int32 shown, max_first, first, grab, wx, ww;

  if((total <= 0) || (disp_xpos_per_sample <= 0.0))
  {
    tp_i2c_wait_for_touch_release();
    return;
  }

  shown = (int32)(725.0 / disp_xpos_per_sample);
  max_first = total - shown;

  if(max_first < 0)
    max_first = 0;

  wx = ((disp_first_sample * 723) / total) + 4;
  ww = (shown * 723) / total;

  if(ww < 5)
    ww = 5;

  //Grab the window where it is touched, or centre it on the touch when outside it
  if(((int32)xtouch >= wx) && ((int32)xtouch < (wx + ww)))
    grab = (int32)xtouch - wx;
  else
    grab = ww / 2;

  while(havetouch)
  {
    first = ((((int32)xtouch - grab) - 4) * total) / 723;

    if(first < 0)
      first = 0;

    if(first > max_first)
      first = max_first;

    //The display derives the first sample from the trigger position, so set that
    scopesettings.triggerhorizontalposition = (int32)(((int32)disp_trigger_index - first) * disp_xpos_per_sample);
    previous_trigger_point_position = scopesettings.triggerhorizontalposition;

    //Redraw at once, also when stopped
    scope_display_trace_data();

    tp_i2c_read_status();
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00s5: save the boot menu and default start choice (was in close_open_menus for the Other settings fold-out)

void scope_save_boot_settings(void)
{
  volatile uint8 *ptr = STARTUP_CONFIG_ADDRESS;

  //if(boot_menu_start == 1) boot_menu_start = 0x05;                      //update firmware always with boot menu
  //if (dev_mode == 0) {if(boot_menu_start > 0) boot_menu_start |= 0x04;} //update and FEL firmware always with boot menu for user
  ptr[0] = boot_menu_start;
  //SAVE the display configuration sector from DRAM to SDcart   //save boot menu and default start
  sd_card_write(DISPLAY_CONFIG_SECTOR, 1, (uint8 *)0x81BFFC00);

  //v1.01d0: the decoder settings too (sector 711; the decoder start settings are on the settings page)
  scope_dec_settings_save();
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00s7: the full screen settings page (drawing in menu.c, settings_page_*). A touch on a tab shows its card, a touch
//on a switch changes it, a slider follows the finger, Baseline calibration runs its texts, the Clock tab has the RTC
//panel. Close puts the screen back as it was and saves the boot settings.

//v1.01e8: the FPGA as "AL3 0x3050" (the family of its version word)
static void capcal_fpga_name(char *t)
{
  static const char *const fam[5] = { "?", "FNIRSI", "EF2L45", "AL3", "EP4" };
  uint32 f = fpgasettings.fpga_version >> 12, k;
  char  *p;

  my_strcpy(t, (char *)fam[(f < 5) ? f : 0]);
  my_strcat(t, " 0x");

  for(p = t; *p; p++);

  for(k = 0; k < 4; k++)
    *p++ = "0123456789ABCDEF"[(fpgasettings.fpga_version >> (12 - (k * 4))) & 15];

  *p = 0;
}

//v1.01e8: one channel's result appended to t: "CH1: clean 3-5, chosen 4" or "CH2: no clean stage, best is 3 (23 bad
//words)"; a channel without a clean stage sets its bit in *dirty
static void capcal_desc(char *t, uint32 ch, const uint32 *c, uint32 chosen, uint32 *dirty)
{
  uint32 s, lo = 0, hi = 0, best = 2;
  char   n[12];

  my_strcpy(t, (ch == 2) ? "CH2: " : "CH1: ");

  for(s = 2; s <= 5; s++)
  {
    if(c[s - 2] == 0)
    {
      if(!lo) lo = s;
      hi = s;
    }

    if(c[s - 2] < c[best - 2])
      best = s;
  }

  if(lo)
  {
    my_strcat(t, "clean ");
    my_uint_to_str(n, lo);
    my_strcat(t, n);

    if(hi != lo)
    {
      my_strcat(t, "-");
      my_uint_to_str(n, hi);
      my_strcat(t, n);
    }

    my_strcat(t, ", chosen ");
    my_uint_to_str(n, chosen ? chosen : 3);
    my_strcat(t, n);
  }
  else
  {
    my_strcat(t, "no clean stage, best is ");
    my_uint_to_str(n, best);
    my_strcat(t, n);
    my_strcat(t, " (");
    my_uint_to_str(n, c[best - 2]);
    my_strcat(t, n);
    my_strcat(t, " bad words)");
    *dirty |= (ch == 2) ? 2 : 1;
  }
}

void handle_settings_page(void)
{
  static int tab = 0;
  volatile uint8 *ptr = STARTUP_CONFIG_ADDRESS;
  int    t, sec, idx, id, x, y;
  uint8  tmp, maxlight = scopesettings.maxlight;
  uint32 clock_ticks = 0;

  //Read the boot config (as the Other settings fold-out did)
  boot_menu_start = ptr[0] & 0x07;

#if 0 //v1.01f3: page_save_screen (the main menu area as it is under the menu)
  //Save the whole screen
  display_set_destination_buffer(displaybuffer4);
  display_copy_rect_from_screen(0, 0, 800, 480);
#endif
  //Save the whole screen; opened from the main menu: the copy without the menu, so Close puts back the final screen at
  //once (the caller then restores the same pixels under the menu)
#if 0 //v1.01m4: opened from the diagnostics the screen is their page: the scope screen is the one they keep
  page_save_screen(displaybuffer4, settings_from_main_menu);
#endif
  if(page_in_diag)
    memcpy(displaybuffer4, displaybuffer2, SCREEN_SIZE * sizeof(uint16));
  else
    page_save_screen(displaybuffer4, settings_from_main_menu);

  page_in_settings = 1;     //v1.01m4

  calibrationopen = 0;

  settings_page_draw(tab);

  //v1.01c2: a calibration started here must not draw the scope's top bar over the page
  calibration_no_topbar = 1;

  while(1)
  {
    tp_i2c_read_status();

    if(!havetouch)
    {
      //v1.00t0: the current time on the Clock tab, twice a second
      if((tab == SETTINGS_TAB_CLOCK) && ((timer0_get_ticks() - clock_ticks) >= 500))
      {
        clock_ticks = timer0_get_ticks();
        settings_item_pos(tab, 1, 0, &x, &y);
        settings_clock_now(x, y, settings_item_w(tab, 1));

        //v1.01c4: the clock chip line with the temperature (section 0, item 1: OS_CLOCKSTAT)
        settings_page_item(tab, 0, 1, 0);
      }

      continue;
    }

    display_set_screen_buffer((uint16 *)maindisplaybuffer);

    //The baseline calibration texts first while they are shown
    if(calibrationopen)
    {
      if(handle_calibration_touch())
        continue;

      //A touch outside the text closes it (that touch does nothing else)
      settings_calibration_close();
      tp_i2c_wait_for_touch_release();
      continue;
    }

    t = settings_tab_at(xtouch, ytouch);

    //Close
    if(t == SETTINGS_TABS)
    {
      tp_i2c_wait_for_touch_release();

      //v1.01m4: opened from the diagnostics: Close closes them too
      if(page_in_diag)
        page_close_all = 1;

      break;
    }

    //v1.01m4: Diagnostics: opened from the diagnostics = back to them; else the diagnostics inside this page
    if(settings_diag_button_at(xtouch, ytouch))
    {
      settings_diag_button(1);
      tp_i2c_wait_for_touch_release();
      settings_diag_button(0);

      if(page_in_diag)
        break;

      handle_diagnostic_view_touch();

      if(page_close_all)
        break;

      display_set_screen_buffer((uint16 *)maindisplaybuffer);
      settings_page_draw(tab);
      continue;
    }

    //Another tab
    if(t >= 0)
    {
      tp_i2c_wait_for_touch_release();

      if(t != tab)
      {
        tab = t;
        settings_page_draw(tab);
      }

      continue;
    }

    if(!settings_item_at(tab, xtouch, ytouch, &sec, &idx))
    {
      tp_i2c_wait_for_touch_release();
      continue;
    }

    id = settings_item_id(tab, sec, idx);
    settings_item_pos(tab, sec, idx, &x, &y);

    //v1.01c3: the clock chip line is only a text
    if(id == OS_CLOCKSTAT)
    {
      tp_i2c_wait_for_touch_release();
      continue;
    }

    //v1.00x9: trigger position Min / Max (5 % steps) and trigger hysteresis (FPGA 0x2050) sliders
    if((id == OS_TRIGMIN) || (id == OS_TRIGMAX) || (id == OS_TRIGHYST))
    {
      int    w = settings_item_w(tab, sec), bx, bw, v, smin, smax, sstep;
      uint8 *value = settings_slider_value(id);

      settings_slider_bar(x, w, &bx, &bw);
      settings_slider_range(id, &smin, &smax, &sstep);

      if(!settings_slider_enabled(id))
      {
        tp_i2c_wait_for_touch_release();
        continue;
      }

      while(havetouch)
      {
        //Nearest step under the finger
        v = smin + ((((int)xtouch - bx) * (smax - smin)) + (bw / 2)) / bw;
        v = ((v + (sstep / 2)) / sstep) * sstep;

        if(v < smin) v = smin;
        if(v > smax) v = smax;

        if(v != *value)
        {
          *value = (uint8)v;
          settings_slider_draw(x, y, w, id);

          if(id == OS_TRIGHYST)
            fpga_set_trigger_hysteresis();
        }

        tp_i2c_read_status();
      }

      //A Min / Max position in use moves with its setting
      if(((id == OS_TRIGMIN) && (scopesettings.trigger_position_mem == 1)) || ((id == OS_TRIGMAX) && (scopesettings.trigger_position_mem == 3)))
        calculate_trigger_position_mem();

      continue;
    }

    //Sliders follow the finger (v1.00s8: the wide sliders of the page)
    if((id == OS_SCREENBRIGHT) || (id == OS_GRIDBRIGHT))
    {
      int    w = settings_item_w(tab, sec), bx, bw, v;
      uint8 *value = (id == OS_SCREENBRIGHT) ? &scopesettings.screenbrightness : &scopesettings.gridbrightness;

      settings_slider_bar(x, w, &bx, &bw);

      //The user brightness instead of the maximum light (as the old screen brightness item did)
      if((id == OS_SCREENBRIGHT) && scopesettings.maxlight)
        scope_set_maxlight(0);

      while(havetouch)
      {
        v = (((int)xtouch - bx) * 100) / bw;

        if(v < 0)   v = 0;
        if(v > 100) v = 100;

        if(v != *value)
        {
          *value = (uint8)v;
          settings_slider_draw(x, y, w, id);

          if(id == OS_SCREENBRIGHT)
            fpga_set_translated_brightness();
        }

        tp_i2c_read_status();
      }

      continue;
    }

    //v1.01e8: the device name from the keyboard (it covers the whole screen: the page drawn again after it)
    if(id == OS_DEVNAME)
    {
      tp_i2c_wait_for_touch_release();
      scope_device_name_edit();
      settings_page_draw(tab);
      continue;
    }

    //v1.01e1: IR remotes: Export to \\ir_export, Import from \\ir_import (merged), the result in a dialog
    if(id == OS_IRREM)
    {
      //v1.01e2: the bigger buttons (Export from w - 210, Import from w - 102, 92 wide); Import asks first, the results
      //with Close
      int  w = settings_item_w(tab, sec), ex = ((int)xtouch >= (x + w - 210)) && ((int)xtouch < (x + w - 118));
      int  im = ((int)xtouch >= (x + w - 102)) && ((int)xtouch < (x + w - 10));
      char msg[48], q[48];

      tp_i2c_wait_for_touch_release();

      if(ex)
      {
        uint32 n, bad;

        //v1.01e5: the box at once with the progress, the result in it
        msg[0] = 0;
        scope_busy_open("IR remotes: Export", "Exporting...", 0x002080FF);
        n   = scope_ir_export(msg);
        bad = !n || (my_strstr(msg, "failed") != 0) || (my_strstr(msg, "No folder") != 0);
        scope_busy_done(msg, bad ? RED_COLOR : GREEN_COLOR);
      }
      else if(im)
      {
        uint32 n = scope_ir_import_check();

        //v1.01e3: the frame green as the Import button
        if(n == 0xFFFFFFFF)
          scope_msg_box_c("Folder \\ir_import created,", "copy remote files into it", 0x0040A040, WHITE_COLOR);
        else if(!n)
          scope_msg_box_c("\\ir_import is empty", "copy remote files into it", 0x0040A040, WHITE_COLOR);
        else
        {
          my_strcpy(q, "Import ");
          my_uint_to_str(msg, n);
          my_strcat(q, msg);
          my_strcat(q, (n == 1) ? " remote file from \\ir_import?" : " remote files from \\ir_import?");

          if(settings_confirm(q, "New remotes and keys are added,", "nothing is deleted."))
          {
            msg[0] = 0;
            scope_busy_open("IR remotes: Import", "Importing...", 0x0040A040);     //v1.01e5
            scope_ir_import(msg);
            scope_busy_done(msg, my_strstr(msg, " bad") ? RED_COLOR : GREEN_COLOR);
          }
        }
        //v1.01e4: no redraw of the page (the boxes put back their own areas)
      }

      continue;
    }

    //v1.00s8: clock rows, the - and + buttons step the value in the clock chip
    if((id >= OS_HOUR) && (id <= OS_YEAR))
    {
      int w = settings_item_w(tab, sec), minus, value, plus, b = 0;

      settings_clock_buttons(x, w, &minus, &value, &plus);

      if(((int)xtouch >= minus) && ((int)xtouch < (minus + 44)))
        b = 1;
      else if(((int)xtouch >= plus) && ((int)xtouch < (plus + 44)))
        b = 2;

      if(b)
      {
        switch(id)
        {
          case OS_HOUR:   if(b == 2) hourUp();   else hourDown();   break;
          case OS_MINUTE: if(b == 2) minuteUp(); else minuteDown(); break;
          case OS_DAY:    if(b == 2) dayUp();    else dayDown();    break;
          case OS_MONTH:  if(b == 2) monthUp();  else monthDown();  break;
          default:        if(b == 2) yearUp();   else yearDown();   break;
        }

        settings_clock_row(x, y, w, id, b);
        tp_i2c_wait_for_touch_release();
        settings_clock_row(x, y, w, id, 0);
      }
      else
        tp_i2c_wait_for_touch_release();

      continue;
    }

    switch(id)
    {
      case OS_BOOT:
        tmp = (boot_menu_start & 0x04)>>2;
        tmp ^= 1;
        boot_menu_start &= 0x03;
        boot_menu_start |= tmp<<2;
        break;

      case OS_DEFSTART:
        tmp = (boot_menu_start & 0x03);
        if (tmp < 2) tmp++; else tmp = 0;
        boot_menu_start &= 0x04;
        boot_menu_start |= tmp;
        break;

      case OS_REFSTART:    scopesettings.ref_on_startup ^= 1;      break;
      case OS_AUTOSETUP:   scopesettings.new_autosetup ^= 1;       break;
      case OS_LOCKCUR:     scopesettings.lockcursors ^= 1;         break;
      case OS_CONFIRM:     scopesettings.confirmationmode ^= 1;    break;
      case OS_BMPTAG:      tag_in_BMP ^= 1;                        break;
#if 0 //v1.01m3: only the flag (the USB interface stayed as it was until a restart)
      case OS_USBSERIAL:   USB_CH340 ^= 1;                         break;
#endif
      case OS_USBSERIAL:   USB_CH340 ^= 1; usb_device_apply_mode(); break;     //v1.01m3
#if 0 //v1.01f3: manual DC shift calibration removed
      case OS_DCSHIFT:     dc_shift_cal ^= 1;                      break;
#endif
      case OS_DEVMODE:     dev_mode ^= 1;                          break;
      case OS_TRANSPARENT: scopesettings.transparentmeasures ^= 1; break;
      case OS_BODEHINT:    scopesettings.bodehint_off ^= 1;        break;     //v1.00y6
      case OS_TAPVDIV:     scopesettings.tapvdiv_off ^= 1;         break;     //v1.00y6
      case OS_LASTVIEW:    scopesettings.startlastview ^= 1;       break;     //v1.00z4
      case OS_STARTPIC:    scopesettings.startpic_off ^= 1;        break;     //v1.01f6
      //v1.01h9: the edge of an inverted trigger channel, the FPGA gets the edge and the level again
      case OS_INVTRIG:     trig_inv_screen ^= 1; fpga_set_trigger_edge(); fpga_set_trigger_level(); break;
      case OS_TRIGKEEP:    trig_keep_volts ^= 1;                   break;     //v1.01i1
      case OS_SAVENAME:    save_ask_name ^= 1;                     break;     //v1.01i1
      case OS_REFNAME:     ref_show_name ^= 1; scope_ref_names_changed(); break;     //v1.01i1
      case OS_HMOVEBAR:    hmove_bar_only ^= 1;                    break;     //v1.01i4
      case OS_USBPHOTO:    usb_photo_format = (usb_photo_format < 2) ? (usb_photo_format + 1) : 0;  break;     //v1.01k1
      //case OS_I2CON:       scope_i2c_enabled ^= 1;                 break;     //v1.01a3: I2C decoder
      //case OS_I2CAUTO:     scope_i2c_thr_auto ^= 1;                break;
      //case OS_I2C10:       scope_i2c_addr10 ^= 1;                  break;
      case OS_I2CON:       scope_dec_start_on ^= 1;                break;     //v1.01b2: decoder start settings
      case OS_I2CAUTO:     scope_dec_start_next();                 break;
      case OS_I2C10:       scope_dec_start_auto ^= 1;              break;
      case OS_I2CDEC:      scope_dec_btn_on ^= 1;                  break;     //v1.01b6: the Decode button of CTRL switches the decoder on
      //case OS_XYMODE:      scopesettings.xymodedisplay ^= 1;       break;
      case OS_XYMODE:      if(!scope_roll_ui()) scopesettings.xymodedisplay ^= 1;       break;     //v1.00z1: not in the logger roll
      case OS_CSVSCOPE:    scopesettings.csvexport ^= CSV_EXPORT_SCOPE;    break;   //v1.00v3
      case OS_CSVBODE:     scopesettings.csvexport ^= CSV_EXPORT_BODE;     break;
      case OS_CSVSPEC:     scopesettings.csvexport ^= CSV_EXPORT_SPECTRUM; break;
      case OS_CSVDEC:      scopesettings.csvexport ^= CSV_EXPORT_DECODER;  break;     //v1.01c4
      case OS_AUTOSINX:    scopesettings.autosinx_off ^= 1;                break;     //v1.01d5

      //v1.00s8: the clock on / off (as the RTC panel's switch: read the clock when switched on)
      case OS_CLOCKON:
        onoffRTC ^= 1;

        if(onoffRTC)
          get_fattime();
        break;
    }

    //Highlight while touched, then show the new state
    settings_page_item(tab, sec, idx, 1);
    tp_i2c_wait_for_touch_release();
    settings_page_item(tab, sec, idx, 0);

    //Baseline calibration: its start text (handled above until it is closed)
    if(id == OS_BASECAL)
    {
      scope_open_calibration_start_text();
      calibrationopen = 1;
    }

    //v1.00t0: input divider calibration, only after a Yes in the confirmation dialog (it replaces the stored input
    //calibration of both channels). Then the same texts as after a failed baseline calibration: Input CH1 & CH2
    //calibration, 300 mV .. 15 V (handled above until it is closed)
    if(id == OS_INPUTCAL)
    {
      if(settings_confirm("Start the input divider calibration?", "It replaces the stored input calibration", "of CH1 and CH2. Calibration voltages needed."))
      {
        //Save the screen under the calibration texts (as scope_open_calibration_start_text does)
        display_set_destination_buffer(displaybuffer3);
        display_copy_rect_from_screen(CALIBRATION_MENU_XPOS, CALIBRATION_MENU_YPOS, CALIBRATION_MENU_WIDTH, CALIBRATION_MENU_HEIGHT);

        display_set_screen_buffer((uint16 *)maindisplaybuffer);
        calibrationfail = 1;
        calibrationopen = 2;
        scope_show_Input_calibration();
      }
    }

    //v1.00y1: ADC timing calibration (FPGA 0x2050): with no signal on the inputs, then the result with Keep / Undo
    if((id == OS_ADCCAL) && FPGA_IS_153F_PORT())
    {
      //v1.01e8: "a few seconds", the warm up
      if(settings_confirm("Start the ADC timing calibration?", "Disconnect the probes, let the scope warm up 10 min.", "It takes a few seconds."))
      {
        uint32 c1[4], c2[4], k, res;
        uint16 v;
        char   l1[128], l2[128], num[12];     //v1.01e8: longer texts

        //v1.01e6: both channels on and DC coupled while it measures (as they were after it); the box with the progress
        uint8 en1 = scopesettings.channel1.enable, en2 = scopesettings.channel2.enable;
        uint8 cp1 = scopesettings.channel1.coupling, cp2 = scopesettings.channel2.coupling;

        scopesettings.channel1.enable   = 1;
        scopesettings.channel2.enable   = 1;
        scopesettings.channel1.coupling = 0;
        scopesettings.channel2.coupling = 0;
        fpga_set_channel_enable(&scopesettings.channel1);
        fpga_set_channel_enable(&scopesettings.channel2);
        fpga_set_channel_coupling(&scopesettings.channel1);
        fpga_set_channel_coupling(&scopesettings.channel2);
        timer0_delay(100);

        scope_busy_open("ADC timing calibration", "Calibrating...", ORANGE_COLOR);
        fpga_capcal_progress = scope_busy_progress;

        //v1.00y4: MCP's method (offset parked at the carries), a status besides the value
        //v = fpga_adc_capture_calibrate(c1, c2);
        res = fpga_adc_capture_calibrate(c1, c2, &v);

        fpga_capcal_progress = 0;
        scopesettings.channel1.enable   = en1;
        scopesettings.channel2.enable   = en2;
        scopesettings.channel1.coupling = cp1;
        scopesettings.channel2.coupling = cp2;
        fpga_set_channel_enable(&scopesettings.channel1);
        fpga_set_channel_enable(&scopesettings.channel2);
        fpga_set_channel_coupling(&scopesettings.channel1);
        fpga_set_channel_coupling(&scopesettings.channel2);

        if(res == CAPCAL_NO_RESULT)
        {
          //The data did not follow the offset: no result, nothing changed
          //settings_confirm("ADC timing calibration: no result.", "The ADC data did not follow the offset.", "Nothing is changed (Yes / No close).");
          //v1.01e6: in the box: which channel did not move and by how much ("No result: CH1 moved 52, CH2 moved 0 codes")
          int32 m;

          //v1.01e7: a record that did not finish is said as such
          if(fpga_capcal_nocapture)
            my_strcpy(l1, "No capture: the ADC record did not finish");
          else
          {
          my_strcpy(l1, "No result: CH1 moved ");
          m = fpga_capcal_moved1;
          if(m < 0) { my_strcat(l1, "-"); m = -m; }
          my_uint_to_str(num, (uint32)m);
          my_strcat(l1, num);
          my_strcat(l1, ", CH2 moved ");
          m = fpga_capcal_moved2;
          if(m < 0) { my_strcat(l1, "-"); m = -m; }
          my_uint_to_str(num, (uint32)m);
          my_strcat(l1, num);
          my_strcat(l1, " codes");
          }

          scope_cal_log("ADC timing calibration", l1, "", "");     //v1.01e8
          scope_busy_done(l1, RED_COLOR);
        }
        else
        {
        scope_busy_close();     //v1.01e6: the result in its own window (Keep / Undo)

#if 0     //v1.01e8: the result in words (below)

        //"Stages: CH1 n, CH2 n" and "Outliers CH1 a b c d / CH2 a b c d" (stages 2..5)
        my_strcpy(l1, "Result: CH1 stage ");
        my_uint_to_str(num, v & 7);
        my_strcat(l1, num);
        my_strcat(l1, ", CH2 stage ");
        my_uint_to_str(num, (v >> 6) & 7);
        my_strcat(l1, num);

        my_strcpy(l2, "CH1");

        for(k = 0; k < 4; k++)
        {
          my_strcat(l2, " ");
          my_uint_to_str(num, (c1[k] > 999) ? 999 : c1[k]);
          my_strcat(l2, num);
        }

        my_strcat(l2, "   CH2");

        for(k = 0; k < 4; k++)
        {
          my_strcat(l2, " ");
          my_uint_to_str(num, (c2[k] > 999) ? 999 : c2[k]);
          my_strcat(l2, num);
        }

        //Yes keeps and stores the new stages, No goes back to the previous ones
        //if(settings_confirm(l1, l2, "(outliers at stage 2..5)  Keep it?"))
        //  fpgasettings.adc_capsel = v;
        //else
        //  fpga_restore_adc_capture();
        //v1.00y4: only a new result can be kept; the same as power-on or a failed channel changes nothing
        //v1.00z0: green frame for a good result (new stages or all right), red for none or a failed channel
        settings_confirm_frame = ((res == CAPCAL_OK) || (res == CAPCAL_SAME)) ? GREEN_COLOR : RED_COLOR;

        if(res == CAPCAL_OK)
        {
          if(settings_confirm(l1, l2, "(outliers at stage 2..5)  Keep it?"))
            fpgasettings.adc_capsel = v;
          else
            fpga_restore_adc_capture();
        }
        else if(res == CAPCAL_SAME)
        {
          fpgasettings.adc_capsel = 0;    //power-on stage 3 / 3 is right: nothing stored
          settings_confirm("All right: CH1 stage 3, CH2 stage 3 (as at power-on).", l2, "Nothing to store (Yes / No close).");
        }
        else
        {
          settings_confirm("A channel has no clean stage: nothing changed.", l2, "(outliers at stage 2..5) Yes / No close.");
        }

#endif
        //v1.01e8: each channel: its clean stages and the chosen one, or (none clean) the least bad stage; the bad
        //words per stage (">999"), the FPGA, what Yes / No do; all of it into \cal_log.txt; the channels without a
        //clean stage marked (a sign at 200 MSa/s)
        {
          char   l3[96], fp[24];
          uint32 now = fpgasettings.adc_capsel ? fpgasettings.adc_capsel : 0x06DB, dirty = 0;

          capcal_fpga_name(fp);

          capcal_desc(l1, 1, c1, v & 7, &dirty);
          my_strcat(l1, "   ");
          capcal_desc(l1 + my_strlen(l1), 2, c2, (v >> 6) & 7, &dirty);

          my_strcpy(l2, "Bad words at stage 2..5: CH1");

          for(k = 0; k < 4; k++)
          {
            my_strcat(l2, (c1[k] > 999) ? " >" : " ");
            my_uint_to_str(num, (c1[k] > 999) ? 999 : c1[k]);
            my_strcat(l2, num);
          }

          my_strcat(l2, ", CH2");

          for(k = 0; k < 4; k++)
          {
            my_strcat(l2, (c2[k] > 999) ? " >" : " ");
            my_uint_to_str(num, (c2[k] > 999) ? 999 : c2[k]);
            my_strcat(l2, num);
          }

          settings_confirm_frame = ((res == CAPCAL_OK) || (res == CAPCAL_SAME)) ? GREEN_COLOR : RED_COLOR;

          if(res == CAPCAL_OK)
          {
            //"Yes = keep 4 / 4, No = stay at 3 / 3 (FPGA AL3 3050)"
            my_strcpy(l3, "Yes = keep ");
            my_uint_to_str(num, v & 7);
            my_strcat(l3, num);
            my_strcat(l3, " / ");
            my_uint_to_str(num, (v >> 6) & 7);
            my_strcat(l3, num);
            my_strcat(l3, ", No = stay at ");
            my_uint_to_str(num, now & 7);
            my_strcat(l3, num);
            my_strcat(l3, " / ");
            my_uint_to_str(num, (now >> 6) & 7);
            my_strcat(l3, num);
            my_strcat(l3, " (");
            my_strcat(l3, fp);
            my_strcat(l3, ")");

            if(settings_confirm(l1, l2, l3))
            {
              fpgasettings.adc_capsel = v;
              scope_cal_log("ADC timing calibration", l1, l2, "Kept");
            }
            else
            {
              fpga_restore_adc_capture();
              scope_cal_log("ADC timing calibration", l1, l2, "Not kept");
            }
          }
          else if(res == CAPCAL_SAME)
          {
#if 0 //v1.01m1: 0 showed "not calibrated" and left 0x63 unwritten at boot (the bitstream's reset value was trusted)
            fpgasettings.adc_capsel = 0;    //power-on stage 3 / 3 is right: nothing stored
            my_strcpy(l3, "As at power-on (3 / 3): nothing to store (");
#endif
            //v1.01m1: the verified 3 / 3 (0x06DB) stored: written into the FPGA at every start (fnirsi_1013d_scope.c)
            fpgasettings.adc_capsel = v;
            fpga_restore_adc_capture();
            my_strcpy(l3, "As at power-on (3 / 3): stored as verified (");
            my_strcat(l3, fp);
            my_strcat(l3, ")");
            settings_confirm(l1, l2, l3);
            scope_cal_log("ADC timing calibration", l1, l2, l3);
          }
          else
          {
            my_strcpy(l3, "Nothing is changed. Check the FPGA (");
            my_strcat(l3, fp);
            my_strcat(l3, (dirty & 2) ? ") / ADC2" : ") / ADC1");
            settings_confirm(l1, l2, l3);
            scope_cal_log("ADC timing calibration", l1, l2, l3);
          }

          //The channels without a clean stage (0 when both have one)
          scope_adc_dirty_set(dirty);
        }

        settings_confirm_frame = RED_COLOR;
        }
      }
    }
  }

  calibrationopen = 0;

  //v1.01m4: back to the diagnostics (their switch button): no scope screen in between, they draw their page again
  if(page_in_diag && !page_close_all)
  {
    calibration_no_topbar = 0;
    page_in_settings = 0;
    scope_save_boot_settings();
    return;
  }

  //Back to the screen as it was
  display_set_source_buffer(displaybuffer4);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 0, 800, 480);

  //v1.01c2: the calibration on this page changed settings (trigger mode AUTO ...) without drawing them over the page:
  //the scope's top bar drawn now over the screen put back
  calibration_no_topbar = 0;
  scope_trigger_settings(0);
  scope_acqusition_settings(0);
  scope_channel_settings(&scopesettings.channel1, 0);
  scope_channel_settings(&scopesettings.channel2, 0);

  //Clock switched off: clear the time on the screen (as the RTC panel's switch did)
  if(!onoffRTC)
  {
    display_set_fg_color(BLACK_COLOR);
    display_fill_rect(TIME_TEXT_XPOS, TIME_TEXT_YPOS, TIME_TEXT_WIDTH, TIME_TEXT_HEIGHT);
  }

  //The sun icon follows when the maximum light was switched off by the screen brightness slider
  if(maxlight != scopesettings.maxlight)
    scope_maxlight_item(0);

  scope_save_boot_settings();

  //v1.01m4
  page_in_settings = 0;

  if(!page_in_diag)
    page_close_all = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00s7: the RTC settings panel touch handling, taken from the system settings menu loop so the settings page uses it too

void handle_rtc_touch(void)
{
        //Check if on RTC is pushed
        if((ytouch >= 405) && (ytouch <= 470))
        {
          //Toggle the ON/OFF RTC state
          onoffRTC ^= 1;
              
          if (onoffRTC)
          { //Read time for RTC
            get_fattime();    
            //Show the state
            scope_system_settings_hour_item_value(); 
            scope_system_settings_minute_item_value(); 
            scope_system_settings_day_item_value(); 
            scope_system_settings_month_item_value(); 
            scope_system_settings_year_item_value(); 
          } else       
              {//Clear TIME on display
                display_set_fg_color(BLACK_COLOR);
                //display_fill_rect(647, 5, 50, 13);
                display_fill_rect(TIME_TEXT_XPOS, TIME_TEXT_YPOS, TIME_TEXT_WIDTH, TIME_TEXT_HEIGHT);
              }

          //Show the state
          scope_display_slide_button(530, 419, onoffRTC, GREEN_COLOR); 
        }
        
        //Check if year (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 354) && (ytouch <= 378))
        {       
          //Decrement year and sent to RTC
          yearDown();

          //Show the state
          scope_system_settings_year_item_value(); 
        }
        
        //Check if year (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 354) && (ytouch <= 378))
        {
          //Increment year and sent to RTC
          yearUp();
                    
          //Show the state
          scope_system_settings_year_item_value();
        }
        
        //Check if month (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 295) && (ytouch <= 319))
        {
          //Decrement month and sent to RTC
          monthDown();

          //Show the state
          scope_system_settings_month_item_value(); 
        }
        
        //Check if month (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 295) && (ytouch <= 319))
        {
          //Increment month and sent to RTC
          monthUp();
                    
          //Show the state
          scope_system_settings_month_item_value();
        }
        //Check if day (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 237) && (ytouch <= 261))
        {
          //Decrement day and sent to RTC
          dayDown();

          //Show the state
          scope_system_settings_day_item_value(); 
        }
        
        //Check if day (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 237) && (ytouch <= 261))
        {
          //Increment day and sent to RTC
          dayUp();
                    
          //Show the state
          scope_system_settings_day_item_value();
        }
        
        //Check if minutes (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 178) && (ytouch <= 202))
        {
          //Decrement minutes and sent to RTC
          minuteDown();

          //Show the state
          scope_system_settings_minute_item_value(); 
        }
        
        //Check if minutes (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 178) && (ytouch <= 202))
        {
          //Increment minutes and sent to RTC
          minuteUp();
                    
          //Show the state
          scope_system_settings_minute_item_value();
        }
        
        //Check if hours (<) being touched
        if((xtouch >= 420) && (xtouch <= 450) && (ytouch >= 119) && (ytouch <= 143))
        {
          //Decrement hours and sent to RTC
          hourDown();

          //Show the state
          scope_system_settings_hour_item_value(); 
        }
        
        //Check if hours (>) being touched
        if((xtouch >= 540) && (xtouch <= 572) && (ytouch >= 119) && (ytouch <= 143))
        {
          //Increment hours and sent to RTC
          hourUp();
                    
          //Show the state
          scope_system_settings_hour_item_value();
        }
        
        //Wait until touch is released
        tp_i2c_wait_for_touch_release();
      }

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00s7: the baseline calibration texts, taken from the system settings menu loop so the settings page uses them too.
//Returns 1 when the touch was on the calibration text, 0 when it was outside it.

void settings_calibration_close(void)
{
  //Put back what was under the calibration text
  display_set_source_buffer(displaybuffer3);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(CALIBRATION_MENU_XPOS, CALIBRATION_MENU_YPOS, CALIBRATION_MENU_WIDTH, CALIBRATION_MENU_HEIGHT);

  calibrationopen = 0;
}

int handle_calibration_touch(void)
{
      //Check on calibration start text opened and being touched
      if((calibrationopen == 1) && (xtouch >= 395) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
      {
        //Check if touch is on the button
        if((xtouch >= 517) && (xtouch <= 583) && (ytouch >= 230) && (ytouch <= 272))
        {
          //Highlight the button
          scope_display_ok_button(517, 230, 1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();

          //Show the baseline calibration active text
          scope_show_calibrating_text();
          ///*
          //Start the calibration process
          //v1.01c2: on the settings page the calibration does not draw the scope's top bar (calibration_no_topbar)
          if(scope_do_baseline_calibration() == 0)//docasne vypnute
            {
            //if (dev_mode) display_decimal(500, 400, failflag);
            //Show the Offset calibration FAILED text
            scope_show_calibration_fail();
            //Cancel Input calibration
            calibrationfail = 0;
            timer0_delay(1500);
            } 
            else
          //*/  //Show the calibration successful text if all went well
            scope_show_calibration_done_text();   

          //Signal calibration has been done
          calibrationopen = 2;
                    
          //Close menu if confirmation mode is inactive & calibration is OK, delay 700ms
          if((!scopesettings.confirmationmode)&&(!calibrationfail)) {timer0_delay(700);settings_calibration_close();return(1);}
          
          timer0_delay(1000);   //700
          //Show the Input calibration text 
          if (calibrationfail) scope_show_Input_calibration();  
        }   
      }
      //-********************************************************************************************************
      //Check on Input_calibration text opened and OK touched
      else if((calibrationfail) && (calibrationopen == 2) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
      {
          //Highlight the button
          scope_display_ok_button(517, 230, 1);

          //Wait until touch is released
          tp_i2c_wait_for_touch_release();
            
          //Show the calibration text 300mV
          scope_show_calibrating_300mV_text();

          //Signal calibration 300mV
          calibrationopen = 3; 
      }
      
      //Check on calibrating_300mV text opened and OK touched
      else if((calibrationopen == 3) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
      { 
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //GO calibration 300mV for settings calibrationopen = 3;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 300mV
            if (!calibrationfail) scope_show_calibrating_600mV_text();
      }
      
      //Check on calibrating_600mV text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 4) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 600mV for settings calibrationopen = 4;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 300mV
            if (!calibrationfail) scope_show_calibrating_1_5V_text();
            }
      
      //Check on calibrating_1.5V text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 5) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 1.5V for settings calibrationopen = 5;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 300mV
            if (!calibrationfail) scope_show_calibrating_3V_text();
            }
      
      //Check on calibrating 3V text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 6) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 3V for settings calibrationopen = 6;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 300mV
            if (!calibrationfail) scope_show_calibrating_7_5V_text();
            }
      
      //Check on calibrating 7.5V text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 7) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 7.5V for settings calibrationopen = 7;
            scope_input_calibration();

            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            //Show the calibration text 15V
            if (!calibrationfail) scope_show_calibrating_15V_text();
            }
      
      //Check on calibrating 15V text opened and OK touched
      else if((!calibrationfail) && (calibrationopen == 8) && (xtouch >= 495) && (xtouch <= 594) && (ytouch >= 223) && (ytouch <= 280))
            {
            //Highlight the button
            scope_display_ok_button(517, 230, 1);
            
            //if no fail GO calibration 15V for settings calibrationopen = 8;
            scope_input_calibration();
            
            //Wait until touch is released
            tp_i2c_wait_for_touch_release();
            
            if (calibrationfail)
                //Show the calibration FAILED text
                scope_show_Input_calibration_fail();
            else
                {
                //Save input_calibration data do SDcart
                scope_save_input_calibration_data();
                //Show the calibration successful text
                scope_show_Input_calibration_done();  
                }
            } 
      
      //-**************************************************************************************************************
      //Check on calibration done text opened and being touched
      else if((calibrationopen == 9) && (xtouch >= 395) && (xtouch <= 580) && (ytouch >= 223) && (ytouch <= 280))  //505    
        {
        //Nothing to do here so wait until touch is released
        tp_i2c_wait_for_touch_release();
        }
      else
        return(0);

  return(1);
}
