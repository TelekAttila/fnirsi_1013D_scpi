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
#include "sd_card_interface.h"
#include "display_lib.h"
#include "ff.h"
#include "DS3231.h"

#include "usb_interface.h"
#include "variables.h"

#include "sin_cos_math.h"
#include "ref_and_math.h"     //v1.00z7

//sinx
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

//endsinx

  #include <stdint.h>
#include <stddef.h>  // Pre definíciu size_t

#include <string.h>
//----------------------------------------------------------------------------------------------------------------------------------


//----------------------------------------------------------------------------------------------------------------------------------
 
#include "ff.h"
#include "stdint.h"

// --- Constants defining file structure ---
#define SETTINGS_SIZE   0x320   // 800 bytes for settings
#define CH1_START       0x320
#define CH2_START       0xED8
#define CH_SAMPLES      3000

// --- Read 32-bit little-endian value ---
static uint32_t read_le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

// --- Write text to file (no stdlib) ---
static void write_text(FIL *fp, const char *txt)
{
    UINT bw;
    uint32_t len = 0;
    const char *p = txt;
    while (*p++) len++;
    f_write(fp, txt, len, &bw);
}

// --- Write unsigned integer as ASCII ---
static void write_uint(FIL *fp, uint32_t value)
{
    char buf[12];
    char *p = buf + 11;
    *p = 0;
    if (value == 0)
    {
        *(--p) = '0';
    }
    else
    {
        while (value && p > buf)
        {
            *(--p) = '0' + (value % 10);
            value /= 10;
        }
    }
    write_text(fp, p);
}




//----------------------------------------------------------------------------------------------------------------------------------

void scope_get_long_timebase_data(void)
{
  //Default timeout for 50S/div
  uint32    timeout = 1000;
  uint32    curticks;

  
  if((scopesettings.runstate)&&(!triggerlong)&&(scopesettings.triggermode))
        {scope_check_long_trigger();}
  
  //Check if run or stop mode - 1-Run mode
  if((scopesettings.runstate)&&(triggerlong))
  {
      
    //Get the delay setting based on the time base
    switch(scopesettings.timeperdiv)
    {
    //50S/div
    case 0:
      timeout = 1000;
      break;
    //20S/div
    case 1:
      timeout = 400;
      break;

    //10S/div
    case 2:
      timeout = 200;
      break;

    //5S/div
    case 3:
      timeout = 100;
      break;

    //2S/div
    case 4:
      timeout = 40;
      break;

    //1S/div
    case 5:
      timeout = 20;
      break;

    //500mS/div
    case 6:
      timeout = 10;
      break;

    //200mS/div
    case 7:
      timeout = 4;
      break;

    //100mS/div
    case 8:
      timeout = 2;
      break;
      
    default:
        break;      
    }
  
    //Make the timeout timer tick related by adding it to the previous capture
    //timeout += scopesettings.previoustimerticks;
    timeout += previoustimerticks;
  
    //For smaller timeouts (500mS/div, 200mS/div and 100mS/div) stay in the wait loop even if there is touch
    //while((scopesettings.timeperdiv > 5) || (havetouch == 0))
    while((havetouch == 0))
    {
        //Get the current ticks
        curticks = timer0_get_ticks();
  
        //Check if there is a timeout
        //While technically prone to error on timer ticks overflow the scope has to be running for >49 days before it occurs
        if(curticks >= timeout)
        {
            //Save the current ticks for next timeout and bail out the loop
            //scopesettings.previoustimerticks = curticks;
            previoustimerticks = curticks;
            goto skip_delay;
        }
    
        //Scan the touch panel to see if there is user input
        tp_i2c_read_status();
    }
    
  //Wait an extra 40 milliseconds when there was touch
    timer0_delay(30);
  
    skip_delay:

      //flag signal is triggered=1 for auto mode
    if ( scopesettings.count > (scopesettings.samplecount-2)) //2998
    {   
        //single mode trigger
        if(scopesettings.triggermode == 1) 
        {   //stop scope
            scopesettings.runstate = 0;//ok
            //Show this on the screen
            scope_run_stop_text();
  
            //Check in which state the right menu is in, Button back to inactive state
            if(scopesettings.rightmenustate == 0) scope_run_stop_button(0);
        
            triggerlong = 0;
        }
        //auto mode trigger
        if(scopesettings.triggermode == 2) scope_preset_values();
    }
    
    if ( scopesettings.count > (scopesettings.samplecount-1))   //2999 
    {   scopesettings.count = 0;      //reset buffer pointer 
    
        //Draw the grid lines and dots based on the grid brightness setting
        scope_draw_grid();
    
        //Draw the signal center, trigger level and trigger position pointers
        scope_draw_pointers();
        //disp_first_sample = 0;
    }

    //Check channel 1 is enabled
    if(scopesettings.channel1.enable) 
        //Read, accumulate and average 10 bytes of channel 1 trace data
        scopesettings.channel1.tracebuffer[scopesettings.count] = fpga_average_trace_data(&scopesettings.channel1);

    //Check channel 2 is enabled
    if(scopesettings.channel2.enable)   
        //Read, accumulate and average 10 bytes of channel 2 trace data
        scopesettings.channel2.tracebuffer[scopesettings.count] = fpga_average_trace_data(&scopesettings.channel2);


    if ( scopesettings.xpos >726) //725
    {
        //Use a separate buffer to clear the screen
        display_set_screen_buffer(displaybuffertmp);//1

        //Clear the trace portion of the screen
        display_set_fg_color(BLACK_COLOR);
        display_fill_rect(0, 48, 730, 432); //403
    

        //Check if not in waveform view mode (Scope mode) with grid disabled
        if((!scopesettings.waveviewmode) || (scopesettings.gridenable))
        {
            //Draw the grid lines and dots based on the grid brightness setting
            scope_draw_grid();
        }
    
        //Draw the signal center, trigger level and trigger position pointers
        scope_draw_pointers();
    
        //Draw the cursors with their measurement displays
        scope_draw_time_cursors();
        scope_draw_volt_cursors();
        scope_display_cursor_measurements();
    
        scopesettings.xpos = 4;
        scopesettings.lastx = 3;
    
    
        //Copy it to the actual screen buffer
        display_set_source_buffer(displaybuffertmp);//1
        display_set_screen_buffer((uint16 *)maindisplaybuffer);
        display_copy_rect_to_screen(0, 48, 730, 432); //403
        //display_copy_rect_to_screen(2, 44, 728, 434);       //opravit rozmery
    }
  
      
    //Check channel 1 is enabled
    if(scopesettings.channel1.enable) 
    {     
        //Get the sample CH1
        scopesettings.channel1.sample2 = scope_get_y_sample(&scopesettings.channel1,  scopesettings.count); 

        //Set CH1 display trace color 
        display_set_fg_color(CHANNEL1_COLOR);
        //Draw the line 
        display_draw_line(scopesettings.lastx, scopesettings.channel1.sample1, scopesettings.xpos, scopesettings.channel1.sample2);
        scopesettings.channel1.sample1 =  scopesettings.channel1.sample2;
    }
        
    //Check channel 2 is enabled
    if(scopesettings.channel2.enable) 
    {
        //Get the sample CH2
        scopesettings.channel2.sample2 = scope_get_y_sample(&scopesettings.channel2,  scopesettings.count);
        
            //Set CH2 display trace color 
        display_set_fg_color(CHANNEL2_COLOR);
        //Draw the last line
        display_draw_line(scopesettings.lastx, scopesettings.channel2.sample1, scopesettings.xpos, scopesettings.channel2.sample2);
        scopesettings.channel2.sample1 =  scopesettings.channel2.sample2;
    }
    
    scopesettings.lastx =  scopesettings.xpos;  
    scopesettings.xpos++;
    scopesettings.count++;
    disp_first_sample = scopesettings.count;
    
    //disp_xstart = 3; disp_xend = 727; 
    //scopesettings.triggerhorizontalposition = 375;
    //scopesettings.triggerhorizontalposition = scopesettings.count;
    disp_have_trigger=1;  //musi byt 1 aby nevlozilo sample/2 tj 1500
    
      //Calculate the start and end x coordinates
    
    if (scopesettings.count < 750) { disp_xstart = 0; disp_xend = 750; scopesettings.triggerhorizontalposition = 375;}
    else if (scopesettings.count < 1500) { disp_xstart = 750; disp_xend = 1500; scopesettings.triggerhorizontalposition = 1125;}
    else if (scopesettings.count < 2250) { disp_xstart = 1500; disp_xend = 2250;scopesettings.triggerhorizontalposition = 1875;}
    else if (scopesettings.count < 3000) { disp_xstart = 2250; disp_xend = 3000;scopesettings.triggerhorizontalposition = 2625;}
  //disp_xend = triggerposition + xrange;
    
    
    
    //scope_test_trigerposition_value();
  
  } //end runstate
}

//----------------------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------------------

void scope_check_long_trigger(void)
{
    uint32 sample1AVG = 0;
    uint32 sample2AVG = 0;
    uint32 sample1 = 0;
    uint32 sample2 = 0;
    uint32 level = 0;
    
    level = scopesettings.triggerverticalposition+25;   //+25 compensation
    
    //triggerlong = 1; 
    //scope_run_stop_text();
    
 
      //Check trigger channel 1 or channel 2
    if((scopesettings.triggerchannel == 0)) //channel1
    {
    //Read, accumulate and average 10 bytes of channel 1 trace data multiply
    sample1AVG = fpga_average_trace_data(&scopesettings.channel1);
    timer0_delay(5);
    sample2AVG = fpga_average_trace_data(&scopesettings.channel1);
    //scopesettings.channel1.sample1 = sampleAVG;
    //Get the sample and adjust the data for the correct voltage per div setting
    //sample1 = ((sample1AVG) * scopesettings.channel1.input_calibration[scopesettings.channel1.samplevoltperdiv]) >> VOLTAGE_SHIFTER;
    //sample2 = ((sample2AVG) * scopesettings.channel1.input_calibration[scopesettings.channel1.samplevoltperdiv]) >> VOLTAGE_SHIFTER;
    
    sample1 = ((sample1AVG) * multiply) >> VOLTAGE_SHIFTER;
    sample2 = ((sample2AVG) * multiply) >> VOLTAGE_SHIFTER;
    scopesettings.channel1.sample1 = sample2;
    
    }else
    {                                       //channel2
    //Read, accumulate and average 10 bytes of channel 2 trace data
    sample1AVG = fpga_average_trace_data(&scopesettings.channel2);
    timer0_delay(5);
    sample2AVG = fpga_average_trace_data(&scopesettings.channel2);
    //scopesettings.channel2.sample1 = sampleAVG;
    //Get the sample and adjust the data for the correct voltage per div setting
    //sample = ((sampleAVG) * scopesettings.channel2.input_calibration[scopesettings.channel2.samplevoltperdiv]) >> VOLTAGE_SHIFTER;
    
    //sample1 = ((sample1AVG) * scopesettings.channel2.input_calibration[scopesettings.channel2.samplevoltperdiv]) >> VOLTAGE_SHIFTER;
    //sample2 = ((sample2AVG) * scopesettings.channel2.input_calibration[scopesettings.channel2.samplevoltperdiv]) >> VOLTAGE_SHIFTER;
    
    sample1 = ((sample1AVG) * multiply) >> VOLTAGE_SHIFTER;
    sample2 = ((sample2AVG) * multiply) >> VOLTAGE_SHIFTER;  
    scopesettings.channel2.sample1 = sample2;
    
    }
   
    //if((scopesettings.triggerverticalposition == sample)||(scopesettings.triggerverticalposition == sample+1)) 
    //{triggerlong = 1; scope_run_stop_text();}//scopesettings.triggerhorizontalposition = 3000; }
    
    
    
    if(((scopesettings.triggeredge == 0) && (sample1 < level) && (sample2 >= level)) ||
       ((scopesettings.triggeredge == 1) && (sample1 >= level) && (sample2 < level)))
         {triggerlong = 1; scope_run_stop_text();}
     
     

    
     
}

//----------------------------------------------------------------------------------------------------------------------------------


//----------------------------------------------------------------------------------------------------------------------------------
//**********************************************************************************************************************************
//----------------------------------------------------------------------------------------------------------------------------------
/*
void scope_test_ADoffset_value(void)
{
      display_set_fg_color(BLACK_COLOR);
      //Fill the settings background
      display_fill_rect(550, 0, 100, 220);  //x , y , sirka, vyska
      display_set_fg_color(WHITE_COLOR);
      display_set_font(&font_2);
      //display_text(650, 10, buffertime);
      //uint32 center = (scopesettings.channel1.center * signal_adjusters[scopesettings.channel1.displayvoltperdiv]) >> VOLTAGE_SHIFTER;   
      
       
 // uint32 offset;
  uint32    max1;
  uint32    min1;    
  uint32    p2p1; 
  uint32    center1x; 
  uint32    dcoffset;
  uint32    dcoffsetm;
  
  register uint32 multiply;
  
  PCHANNELSETTINGS settings;
 */
     /* 
    max1 = (scopesettings.channel1.max * scopesettings.channel1.input_calibration[scopesettings.channel1.displayvoltperdiv]) >> VOLTAGE_SHIFTER;
    center1x = (scopesettings.channel1.center * scopesettings.channel1.input_calibration[scopesettings.channel1.displayvoltperdiv]) >> VOLTAGE_SHIFTER;
      //  center1x = (((scopesettings.channel1.center) * multiply ) >> VOLTAGE_SHIFTER);//3289650
    min1= (center1x*scopesettings.channel1.dc_shift_center)/100; 
    
    //min1 = (scopesettings.channel1.min * scopesettings.channel1.input_calibration[scopesettings.channel1.displayvoltperdiv]) >> VOLTAGE_SHIFTER;
    p2p1 = (scopesettings.channel1.peakpeak * scopesettings.channel1.input_calibration[scopesettings.channel1.displayvoltperdiv]) >> VOLTAGE_SHIFTER;
    dcoffset = (scopesettings.channel1.dcoffset * scopesettings.channel1.input_calibration[scopesettings.channel1.displayvoltperdiv]) >> VOLTAGE_SHIFTER;
    dcoffsetm = (scopesettings.channel1.dcoffset * multiply ) >> VOLTAGE_SHIFTER;//3289650
       */
    /*
    settings = &scopesettings.channel1;
    
    multiply=(settings->input_calibration[settings->samplevoltperdiv]);//(settings->dc_shift_center)/100; ;
    
    //Get the sample and adjust the data  
    max1 = ((settings->maxDC * multiply ) >> VOLTAGE_SHIFTER);//3289650
    center1x = ((settings->centerDC * multiply ) >> VOLTAGE_SHIFTER);//3289650
    //center1x = settings->center;
    min1 = ((settings->minDC * multiply ) >> VOLTAGE_SHIFTER);//3289650
    p2p1 = ((settings->peakpeakDC * multiply ) >> VOLTAGE_SHIFTER);//3289650
    */
    /*
        //Get the sample and adjust the data  
    max1 = settings->maxAS;//3289650
    //center = ((settings->center * multiply ) >> VOLTAGE_SHIFTER);//3289650
    center1x = settings->centerAS;
    min1 = settings->minAS;//3289650
    p2p1 = settings->peakpeakAS;//3289650
    */
    //scopesettings.channel1.dcoffset
      /*
      display_decimal(550, 0, max1 );
      display_decimal(550, 10, center1x);
      display_decimal(550, 20, min1);
      display_decimal(550, 30, p2p1);
      //display_decimal(550, 40, dcoffset);
      //display_decimal(550, 50, dcoffsetm);
    
      display_decimal(600, 0, scopesettings.channel1.max );
      display_decimal(600, 10, scopesettings.channel1.center );
      display_decimal(600, 20, scopesettings.channel1.min );
      display_decimal(600, 30, scopesettings.channel1.peakpeak );
      display_decimal(600, 40, scopesettings.channel1.dcoffset );
      display_decimal(600, 50, scopesettings.channel1.traceposition);
      
      //display_decimal(630, 20, scopesettings.voltcursor1position );
      //display_decimal(630, 30, scopesettings.voltcursor2position );
}
*/
//----------------------------------------------------------------------------------------------------------------------------------
/*
void scope_test_TP(void)
{
  
  #define   positionX  80//450
  #define   positionY  2  //250
  //Draw the background
  //display_fill_rect(159, 116, 226, 36);
  
  display_set_fg_color(BLACK_COLOR);
  //Fill the settings background
  display_fill_rect(positionX, positionY, 80, 95);  //x , y , sirka, vyska
  //display_fill_rect(600, 0, 100, 45);  //x , y , sirka, vyska
  //display_fill_rect(600, 0, 100, 100);  //x , y , sirka, vyska
  //Display the text with the green color
  //display_set_fg_color(GREEN_COLOR);
 */
  /*
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_2);
  display_text(550, 0, "Xtouch");
  display_decimal(550, 10, xtouch_tmp);
  display_text(550, 20, "Ytouch");
  display_decimal(550, 30, ytouch_tmp);//450 320
  display_decimal(550, 40, scopesettings.runstate);//450 320
   */
  /*
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_2);
  display_text(positionX, positionY, "Xtouch");
  display_decimal(positionX, positionY+10, xtouch);
  display_text(positionX, positionY+20, "Ytouch");
  display_decimal(positionX, positionY+30, ytouch);//450 320
   
  display_text(positionX, positionY+50, "Xtouch tmp");
  display_decimal(positionX, positionY+60, xtouch_tmp);
  display_text(positionX, positionY+70, "Ytouch tmp");
  display_decimal(positionX, positionY+80, ytouch_tmp);//450 320
*/
 /* 
  display_text(positionX, positionY+90, "mathmenuopen");
  display_decimal(positionX, positionY+100, mathmenuopen);//450 320
  
  display_text(positionX, positionY+110, "math mode");
  display_decimal(positionX, positionY+120, mathmode);//450 320
  */ 
  /*
  display_set_fg_color(WHITE_COLOR);
  display_set_font(&font_2);
  display_text(600, 0, "Xtouch");
  display_decimal(600, 10, xtouch);
  display_text(600, 20, "Ytouch");
  display_decimal(600, 30, ytouch);//450 320
  */
  /*
  display_text(600, 50, "Xtouch");
  display_decimal(600, 60, xtouch_tmp);
  display_text(600, 70, "Ytouch");
  display_decimal(600, 80, ytouch_tmp);//450 320
  
  
}
*/

void scope_test_longbase_value(void)
{
      display_set_fg_color(BLACK_COLOR);
      //Fill the settings background
      display_fill_rect(550, 0, 100, 220);  //x , y , sirka, vyska
      display_set_fg_color(WHITE_COLOR);
      display_set_font(&font_2);
      //display_text(650, 10, buffertime);

      display_text(550, 10, "sara"); 
      display_decimal(600, 10, scopesettings.samplerate);
      display_text(550, 20, "tpd");
      display_decimal(600, 20, scopesettings.timeperdiv);
   
      display_decimal(600, 30, frequency_per_div[scopesettings.timeperdiv]);
      display_decimal(600, 40, sample_rate[scopesettings.samplerate]);
      
      display_decimal(600, 50, timebase_settings[scopesettings.timeperdiv]);      
}
//----------------------------------------------------------------------------------------------------------------------------------

void scope_test_trigerposition_value(void)
{
  #define   positionX  600
  #define   positionY  100  //250

      display_set_fg_color(BLACK_COLOR);
      //Fill the settings background
      display_fill_rect(positionX, positionY, 100, 220);  //x , y , sirka, vyska
      display_set_fg_color(WHITE_COLOR);
      display_set_font(&font_2);
      //display_text(650, 10, buffertime);

      //display_decimal(600, 0, triggerposition);
      display_decimal(positionX, positionY+10, disp_xstart);
      display_decimal(positionX, positionY+20, disp_xend);
      display_decimal(positionX, positionY+30, disp_first_sample);
      
      display_decimal(positionX, positionY+50, (disp_xstart * 10000) / 42899);
      display_decimal(positionX, positionY+60, (disp_xend * 10000) / 42899);
      
      display_decimal(positionX, positionY+70, scopesettings.triggerhorizontalposition);
      
      
       // thumbnaildata->disp_xstart = (disp_xstart * 10000) / 42899;
       // thumbnaildata->disp_xend   = (disp_xend * 10000) / 42899;
      
      
      //display_decimal(600, 50,  ((disp_trigger_index - disp_first_sample + 1) * 727.0) / (disp_trigger_index - disp_first_sample >= 0 ? (727.0 / disp_xpos_per_sample) : 1));
      //display_decimal(600, 60,  int32 ((disp_trigger_index - disp_first_sample + 1) * 727.0) / (727.0 / disp_xpos_per_sample));
      //display_decimal(600, 50,  (((1500          ) * 727.0) / (727.0 / disp_xpos_per_sample)+15));
      //display_decimal(600, 60,  (((1500 - 3000 ) * 727.0) / (727.0 / disp_xpos_per_sample)));
      
     // (disp_trigger_index - disp_first_sample + 1) / (727.0 / disp_xpos_per_sample)
      
      //display_decimal(600, 70, disp_trigger_index);
      //display_decimal(600, 80, disp_xpos_per_sample);  

      display_decimal(positionX, positionY+210, scopesettings.samplerate);
         
      display_decimal(positionX, positionY+220, scopesettings.timeperdiv);
            
      //display_decimal(600, 230, frequency_per_div[scopesettings.timeperdiv]);
      
}

//----------------------------------------------------------------------------------------------------------------------------------

void scope_test_calibration_value(void)
{
      display_set_fg_color(BLACK_COLOR);
      //Fill the settings background
      display_fill_rect(550, 0, 100, 250);  //x , y , sirka, vyska 220
      display_set_fg_color(WHITE_COLOR);
      display_set_font(&font_2);
      //display_text(650, 10, buffertime);
  
      display_decimal(600, 40, scopesettings.channel1.dc_calibration_offset[0]);
      display_decimal(600, 50, scopesettings.channel1.dc_calibration_offset[1]);
      display_decimal(600, 60, scopesettings.channel1.dc_calibration_offset[2]);
      display_decimal(600, 70, scopesettings.channel1.dc_calibration_offset[3]);
      display_decimal(600, 80, scopesettings.channel1.dc_calibration_offset[4]);
      display_decimal(600, 90, scopesettings.channel1.dc_calibration_offset[5]);
      display_decimal(600, 100, scopesettings.channel1.dc_calibration_offset[6]);
      
      display_decimal(600, 120, scopesettings.channel2.dc_calibration_offset[0]);
      display_decimal(600, 130, scopesettings.channel2.dc_calibration_offset[1]);
      display_decimal(600, 140, scopesettings.channel2.dc_calibration_offset[2]);
      display_decimal(600, 150, scopesettings.channel2.dc_calibration_offset[3]);
      display_decimal(600, 160, scopesettings.channel2.dc_calibration_offset[4]);
      display_decimal(600, 170, scopesettings.channel2.dc_calibration_offset[5]);
      display_decimal(600, 180, scopesettings.channel2.dc_calibration_offset[6]);
      
      display_decimal(600, 210, scopesettings.channel1.adc1compensation);
      display_decimal(600, 220, scopesettings.channel1.adc2compensation);
      display_decimal(600, 230, scopesettings.channel2.adc1compensation);
      display_decimal(600, 240, scopesettings.channel2.adc2compensation);
      
      display_decimal(650, 40, scopesettings.channel1.input_calibration[0]);
      display_decimal(650, 50, scopesettings.channel1.input_calibration[1]);
      display_decimal(650, 60, scopesettings.channel1.input_calibration[2]);
      display_decimal(650, 70, scopesettings.channel1.input_calibration[3]);
      display_decimal(650, 80, scopesettings.channel1.input_calibration[4]);
      display_decimal(650, 90, scopesettings.channel1.input_calibration[5]);
      display_decimal(650, 100, scopesettings.channel1.input_calibration[6]);
      
      display_decimal(650, 120, scopesettings.channel2.input_calibration[0]);
      display_decimal(650, 130, scopesettings.channel2.input_calibration[1]);
      display_decimal(650, 140, scopesettings.channel2.input_calibration[2]);
      display_decimal(650, 150, scopesettings.channel2.input_calibration[3]);
      display_decimal(650, 160, scopesettings.channel2.input_calibration[4]);
      display_decimal(650, 170, scopesettings.channel2.input_calibration[5]);
      display_decimal(650, 180, scopesettings.channel2.input_calibration[6]);
      
    int32   volts;
    int32   value;
    PVOLTCALCDATA vcd;
    
    //Calculate the voltage based on the channel settings
    vcd = (PVOLTCALCDATA)&volt_calc_data[scopesettings.channel2.magnification][scopesettings.channel2.displayvoltperdiv];
    
    //value=scopesettings.channel1.peakpeak;
    value=scopesettings.channel2.max-128;
    
    volts = (value * scopesettings.channel2.input_calibration[5]) >> VOLTAGE_SHIFTER;
    
    volts *= vcd->mul_factor;
      
    display_decimal(650, 190, value);
    display_decimal(650, 200, volts);
    
    display_decimal(600, 190, scopesettings.channel2.displayvoltperdiv);
    display_decimal(600, 200, scopesettings.channel2.magnification);
    
}
//----------------------------------------------------------------------------------------------------------------------------------
//v1.00z0: the first version of the logger roll (v1.00y9, fixed 3000 columns moved down by one per column) kept for
//reference; the new one follows it
#if 0
//----------------------------------------------------------------------------------------------------------------------------------
//v1.00y9: roll mode on the FPGA streaming logger (0x153F port: 0x2050 / 0x3050), as MCP's roll.c / roll_view.c. The
//legacy roll (scope_get_long_timebase_data) reads 0x24 / 0x26, which the port does not have any more, so it showed
//nothing there; older FPGAs keep it.
//Per pass of the main loop: the stream is started for the time base when it does not run, the words written since the
//last pass are read and turned into columns (one column = one pixel = the mean of 2 x wpc samples per channel, both
//cores corrected as the normal readout), and when columns came in the trace area is drawn once: the newest column at
//the right edge, older ones to the left. No waiting: at 100 ms/div a column comes every 2 ms and the picture moves by
//all the columns of the pass. The trigger as the old roll and MCP, on the columns: Auto adds columns for ever (the
//oldest dropped after ROLL_LEN), Single / Normal wait until the trigger channel's column crosses the trigger level in
//the edge's direction, then fill ROLL_LEN columns; Single stops then, Normal waits again. EXT runs as Auto.

#define ROLLF_LEN       3000                  //columns held per channel
#define ROLLF_TBS       9                     //time bases 0 (50 s/div) .. 8 (100 ms/div)
#define ROLLF_X_LAST    726
#define ROLLF_X_FIRST   4
#define ROLLF_COLS      (ROLLF_X_LAST - ROLLF_X_FIRST + 1)

#define ROLLF_WAIT      0
#define ROLLF_RUN       1
#define ROLLF_DONE      2

//Column period = time/div / 50 = wpc x 2 (divider + 1) x 5 ns (MCP roll_plan)
static const uint32 rollf_div[ROLLF_TBS] = { 999999, 999999, 999999, 999999, 999999, 499999, 249999, 99999, 49999 };
static const uint16 rollf_wpc[ROLLF_TBS] = { 100,    40,     20,     10,     4,      4,      4,      4,     4 };

static struct
{
  uint32 count;           //columns held
  uint8  state;
  uint8  cfg[4];          //trigger mode, channel, edge, time base the record was started for
  int32  prev;            //the trigger channel's previous column on screen (-1 none)
  uint32 nw;              //words in the column being summed
  uint32 sum[4];          //CH1 B, CH1 A, CH2 B, CH2 A
} rollf;

static uint8 rollf_words[2048 * 4];

static void rollf_reset(void)
{
  rollf.count = 0;
  rollf.nw    = 0;
  rollf.prev  = -1;
  rollf.sum[0] = rollf.sum[1] = rollf.sum[2] = rollf.sum[3] = 0;

  rollf.cfg[0] = scopesettings.triggermode;
  rollf.cfg[1] = scopesettings.triggerchannel;
  rollf.cfg[2] = scopesettings.triggeredge;
  rollf.cfg[3] = scopesettings.timeperdiv;

  //Auto, or the EXT channel (not in the stream): runs at once
  rollf.state = ((scopesettings.triggermode == 0) || (scopesettings.triggerchannel > 1)) ? ROLLF_RUN : ROLLF_WAIT;
  triggerlong = (rollf.state == ROLLF_RUN);
}

//One channel's column code from the sums of its cores (corrected and inverted as fpga_read_adc_data does)
static uint8 rollf_code(PCHANNELSETTINGS s, uint32 sumb, uint32 suma, uint32 n)
{
  int32 v = (int32)((suma + sumb) + ((int32)n * (s->adc1compensation + s->adc2compensation)));

  v = (v + (int32)n) / (int32)(2 * n);

  if(v < 0)   v = 0;
  if(v > 255) v = 255;

  if(s->invert)
    v = 255 - v;

  return((uint8)v);
}

//A new column at the end of the record (the oldest dropped when full); 1 when it was kept
static uint32 rollf_add(uint8 c1, uint8 c2)
{
  PCHANNELSETTINGS tc = (scopesettings.triggerchannel == 1) ? &scopesettings.channel2 : &scopesettings.channel1;
  int32 level = scopesettings.triggerverticalposition;
  int32 cur;

  if(rollf.state == ROLLF_DONE)
    return(0);

  //The trigger channel's column as a screen height (as the trigger pointer)
  tc->tracebuffer[ROLLF_LEN] = (tc == &scopesettings.channel1) ? c1 : c2;
  cur = 448 - scope_get_y_sample(tc, ROLLF_LEN);

  if(rollf.state == ROLLF_WAIT)
  {
    int crossed = (rollf.prev >= 0) &&
                  (scopesettings.triggeredge ? ((rollf.prev >= level) && (cur < level)) : ((rollf.prev < level) && (cur >= level)));

    rollf.prev = cur;

    if(!crossed)
      return(0);

    rollf.state = ROLLF_RUN;
    triggerlong = 1;
    scope_run_stop_text();
  }

  rollf.prev = cur;

  if(rollf.count == ROLLF_LEN)
  {
    memmove(scopesettings.channel1.tracebuffer, scopesettings.channel1.tracebuffer + 1, ROLLF_LEN - 1);
    memmove(scopesettings.channel2.tracebuffer, scopesettings.channel2.tracebuffer + 1, ROLLF_LEN - 1);
    rollf.count--;
  }

  scopesettings.channel1.tracebuffer[rollf.count] = c1;
  scopesettings.channel2.tracebuffer[rollf.count] = c2;
  rollf.count++;

  //A full Single / Normal record
  if((scopesettings.triggermode != 0) && (scopesettings.triggerchannel <= 1) && (rollf.count == ROLLF_LEN))
  {
    if(scopesettings.triggermode == 1)
    {
      rollf.state = ROLLF_DONE;
      scopesettings.runstate = 0;
      triggerlong = 0;
      scope_run_stop_text();

      if(scopesettings.rightmenustate == 0)
        scope_run_stop_button(0);
    }
    else
    {
      rollf.count = 0;
      rollf.prev  = -1;
      rollf.state = ROLLF_WAIT;
      triggerlong = 0;
      scope_run_stop_text();
    }
  }

  return(1);
}

static void rollf_draw(void)
{
  PCHANNELSETTINGS ch[2] = { &scopesettings.channel1, &scopesettings.channel2 };
  uint32 vis   = (rollf.count < ROLLF_COLS) ? rollf.count : ROLLF_COLS;
  uint32 first = rollf.count - vis, i, c;
  int32  x0 = ROLLF_X_LAST - (int32)vis + 1, y, ly = 0;

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 48, 730, 432);

  if((!scopesettings.waveviewmode) || (scopesettings.gridenable))
    scope_draw_grid();

  for(c = 0; c < 2; c++)
  {
    if(!ch[c]->enable)
      continue;

    display_set_fg_color((c == 0) ? CHANNEL1_COLOR : CHANNEL2_COLOR);

    for(i = 0; i < vis; i++)
    {
      y = scope_get_y_sample(ch[c], first + i);

      if(i)
        display_draw_line(x0 + i - 1, ly, x0 + i, y);
      else
        display_draw_pixel(x0, y);

      ly = y;
    }
  }

  scope_draw_pointers();
  scope_draw_time_cursors();
  scope_draw_volt_cursors();
  scope_display_cursor_measurements();

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 48, 730, 432);

  //As the old roll: the record holds its columns from index 0 (saved roll pictures / waveforms)
  disp_have_trigger = 1;
  disp_first_sample = rollf.count;
}

void scope_roll_logger_pass(void)
{
  uint32 tpd = scopesettings.timeperdiv, gap, k, added = 0;
  int32  n;
  uint8 *w;

  if(!scopesettings.runstate || (tpd >= ROLLF_TBS))
  {
    fpga_logger_stop(1);
    return;
  }

  //Trigger settings or time base changed, or RUN after a Single record: a new record
  if((rollf.state == ROLLF_DONE) || (rollf.cfg[0] != scopesettings.triggermode) || (rollf.cfg[1] != scopesettings.triggerchannel) ||
     (rollf.cfg[2] != scopesettings.triggeredge) || (rollf.cfg[3] != tpd))
  {
    rollf_reset();
    added = 1;
  }

  if(!fpga_logger_running())
  {
    if(fpga_logger_start(rollf_div[tpd]))
    {
      //The stream does not start: stop, so the screen does not stand still without a word
      scopesettings.runstate = 0;
      scope_run_stop_text();

      if(scopesettings.rightmenustate == 0)
        scope_run_stop_button(0);

      return;
    }

    //The time between is not on the trace
    rollf.nw   = 0;
    rollf.prev = -1;
    rollf.sum[0] = rollf.sum[1] = rollf.sum[2] = rollf.sum[3] = 0;
  }

  for(k = 0; k < 4; k++)
  {
    n = fpga_logger_read(rollf_words, 2048, &gap);

    if(n < 0)
      break;

    if(gap)
    {
      rollf.nw   = 0;
      rollf.prev = -1;
      rollf.sum[0] = rollf.sum[1] = rollf.sum[2] = rollf.sum[3] = 0;
      continue;
    }

    if(n == 0)
      break;

    for(w = rollf_words; n > 0; n--, w += 4)
    {
      rollf.sum[0] += w[0];
      rollf.sum[1] += w[1];
      rollf.sum[2] += w[2];
      rollf.sum[3] += w[3];

      if(++rollf.nw == rollf_wpc[tpd])
      {
        added |= rollf_add(rollf_code(&scopesettings.channel1, rollf.sum[0], rollf.sum[1], rollf.nw),
                           rollf_code(&scopesettings.channel2, rollf.sum[2], rollf.sum[3], rollf.nw));
        rollf.nw = 0;
        rollf.sum[0] = rollf.sum[1] = rollf.sum[2] = rollf.sum[3] = 0;
      }
    }
  }

  if(added)
    rollf_draw();
}

#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00z0: roll mode on the FPGA streaming logger (0x153F port: 0x2050 / 0x3050), as MCP's roll.c / roll_view.c, with a
//record as long as the ACQ Memory setting (3000 .. 16000 columns) in a ring (no moving of the record per column).
//The legacy roll (scope_get_long_timebase_data) reads 0x24 / 0x26, which the port does not have, so it showed nothing
//there; older FPGAs keep it.
//Per pass of the main loop: the stream is started for the time base when it does not run, the words written since the
//last pass are read and turned into columns (one column = one pixel = the mean of 2 x wpc samples per channel, both
//cores corrected as the normal readout), and when columns came in the trace area is drawn once: the newest column at
//the right edge. The trigger as the old roll and MCP, on the columns: Auto adds columns for ever (the oldest overwritten
//when the ring is full), Single / Normal wait until the trigger channel's column crosses the trigger level in the
//edge's direction, then fill the record; Single stops then, Normal waits again. EXT runs as Auto.
//The record scroll box under the grid shows the whole record (min / max per pixel, the shown part bright) and, after
//STOP or in a saved roll file, moves the shown part (scope_roll_slider_touch). RUN shows the newest columns again.

#define ROLLF_MINLEN    3000
#define ROLLF_MAXLEN    16000                 //the trace buffers hold MAX_SAMPLE_BUFFER_SIZE (16382) bytes
#define ROLLF_SCRATCH   (ROLLF_MAXLEN + 1)    //a free place in the buffers for the trigger test
#define ROLLF_TBS       9                     //time bases 0 (50 s/div) .. 8 (100 ms/div)
#define ROLLF_X_LAST    726
#define ROLLF_X_FIRST   4
#define ROLLF_COLS      (ROLLF_X_LAST - ROLLF_X_FIRST + 1)

#define ROLLF_WAIT      0
#define ROLLF_RUN       1
#define ROLLF_DONE      2

//Column period = time/div / 50 = wpc x 2 (divider + 1) x 5 ns (MCP roll_plan)
static const uint32 rollf_div[ROLLF_TBS] = { 999999, 999999, 999999, 999999, 999999, 499999, 249999, 99999, 49999 };
static const uint16 rollf_wpc[ROLLF_TBS] = { 100,    40,     20,     10,     4,      4,      4,      4,     4 };

static struct
{
  uint32 len;             //ring length (Memory setting)
  uint32 head;            //where the next column goes
  uint32 count;           //columns held
  uint32 view;            //columns between the newest one and the newest shown (0: the newest at the right edge)
  uint8  state;
  uint8  cfg[4];          //trigger mode, channel, edge, time base the record was started for
  uint16 cfglen;          //record length it was started for
  int32  prev;            //the trigger channel's previous column on screen (-1 none)
  uint8  armed;           //v1.00z1: the trigger is armed (the column went past the level by the hysteresis)
  uint32 nw;              //words in the column being summed
  uint32 sum[4];          //CH1 B, CH1 A, CH2 B, CH2 A
  int32  cmin[2];         //v1.00z5: the lowest / highest corrected sample of the column being summed (CH1, CH2)
  int32  cmax[2];
} rollf;

//v1.00z5: the lowest and highest sample of every column (CH1, CH2) in the same ring as the column means in the trace
//buffers: the Peak / Pro band and Vmax / Vmin of the live record. A saved roll file only has the means.
static uint8 rollf_pmin[2][ROLLF_MAXLEN];
static uint8 rollf_pmax[2][ROLLF_MAXLEN];

//v1.00z5: the part of the record drawn last (roll_draw_record): measurements and CHx -> REF use it
static struct
{
  uint32 len, start, first, vis;
  uint8  peak;            //the min / max ring belongs to it (live record)
} rolld;

uint8 scope_roll_meas = 0;

extern uint32 isqrt(uint32 n);              //fpga_control.c
extern DISPLAYDATA displaydata;             //display_lib.c (current foreground colour)

//v1.01f1: ADC clipping in the roll: the raw rail codes of the column being summed (bit 0 = 0, bit 1 = 255, per channel)
//and how many more columns the trace stays red (as long as a clipped column can be on the screen)
static uint8  rollf_clip_col[2];
static uint32 rollf_clip_hold[2];

//v1.01f1: a finished column: a clipped one makes the trace red for one screen of columns, ADoverload as the normal
//time base sets it (bit 0 bottom, the others top)
static void rollf_clip_column(void)
{
  PCHANNELSETTINGS ch[2] = { &scopesettings.channel1, &scopesettings.channel2 };
  uint32 c;

  for(c = 0; c < 2; c++)
  {
    if(rollf_clip_col[c])
    {
      rollf_clip_hold[c] = ROLLF_COLS;
      ch[c]->ADoverload = ((rollf_clip_col[c] & 1) ? 1 : 0) | ((rollf_clip_col[c] & 2) ? 254 : 0);
    }
    else if(rollf_clip_hold[c])
    {
      if(--rollf_clip_hold[c] == 0)
        ch[c]->ADoverload = 0;
    }

    rollf_clip_col[c] = 0;
  }
}

//v1.00z5: a new column starts
static void rollf_col_clear(void)
{
  rollf.nw = 0;
  rollf.sum[0] = rollf.sum[1] = rollf.sum[2] = rollf.sum[3] = 0;
  rollf.cmin[0] = rollf.cmin[1] = 0x7FFFFFFF;
  rollf.cmax[0] = rollf.cmax[1] = -0x7FFFFFFF;
}

//A saved roll file in the viewer (scope_restore_setup_from_file): its columns from index 0, oldest first
uint32 rollview_count = 0;
static uint32 rollview_view = 0;

static uint8 rollf_words[2048 * 4];

static uint32 rollf_length(void)
{
  //uint32 n = scopesettings.samplecount;
  uint32 n = scopesettings.rollmemory;     //v1.00z4: own setting, the normal record length stays with the FPGA

  if(n < ROLLF_MINLEN) n = ROLLF_MINLEN;
  if(n > ROLLF_MAXLEN) n = ROLLF_MAXLEN;

  return(n);
}

static int32 rollf_ext_prev = -1;     //v1.01h9: the EXT pin level at the last column (-1 not read yet), rollf_ext_fired

static void rollf_reset(void)
{
  rollf.len   = rollf_length();
  rollf.head  = 0;
  rollf.count = 0;
  rollf.view  = 0;
  rollf.prev  = -1;
  rollf_col_clear();     //v1.00z5

  rollf.cfg[0] = scopesettings.triggermode;
  rollf.cfg[1] = scopesettings.triggerchannel;
  rollf.cfg[2] = scopesettings.triggeredge;
  rollf.cfg[3] = scopesettings.timeperdiv;
  rollf.cfglen = (uint16)rollf.len;

#if 0     //v1.01h9: EXT waits for the pin on 0x2050 / 0x3050 (rollf_ext_fired)
  //Auto, or the EXT channel (not in the stream): runs at once
  rollf.state = ((scopesettings.triggermode == 0) || (scopesettings.triggerchannel > 1)) ? ROLLF_RUN : ROLLF_WAIT;
#endif
  //v1.01h9: Auto, or EXT without the pin (older FPGAs): runs at once
  rollf.state = ((scopesettings.triggermode == 0) || ((scopesettings.triggerchannel > 1) && !FPGA_IS_153F_PORT())) ? ROLLF_RUN : ROLLF_WAIT;
  triggerlong = (rollf.state == ROLLF_RUN);
  rollf.armed = 0;
  rollf_ext_prev = -1;     //v1.01h9

  //v1.00z1: the trigger level code for the column test, and RUN / WAIT shown at once
  fpga_set_trigger_level();
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  scope_run_stop_text();
}

//One channel's column code from the sums of its cores (corrected and inverted as fpga_read_adc_data does)
static uint8 rollf_code(PCHANNELSETTINGS s, uint32 sumb, uint32 suma, uint32 n)
{
  int32 v = (int32)((suma + sumb) + ((int32)n * (s->adc1compensation + s->adc2compensation)));

  v = (v + (int32)n) / (int32)(2 * n);

  if(v < 0)   v = 0;
  if(v > 255) v = 255;

  if(s->invert)
  {
    v = 256 - v;     //v1.01h9: mirrored about code 128 (was 255 - v), 0 clipped to 255

    if(v > 255)
      v = 255;
  }

  return((uint8)v);
}

//v1.00z5: the extremes of the finished column as codes (clipped and inverted as the means), for rollf_add
static uint8 rollf_cpk[2][2];

static void rollf_peak(PCHANNELSETTINGS s, uint32 c)
{
  int32 mn = rollf.cmin[c], mx = rollf.cmax[c];

  if(mn < 0) mn = 0;
  if(mn > 255) mn = 255;
  if(mx < 0) mx = 0;
  if(mx > 255) mx = 255;

  if(s->invert)
  {
#if 0     //v1.01h9: mirrored about 127.5
    int32 t = 255 - mn;
    mn = 255 - mx;
    mx = t;
#endif
    //v1.01h9: mirrored about code 128 as rollf_code, 0 clipped to 255
    int32 t = 256 - mn;
    mn = 256 - mx;
    mx = (t > 255) ? 255 : t;

    if(mn > 255)
      mn = 255;
  }

  rollf_cpk[c][0] = (uint8)mn;
  rollf_cpk[c][1] = (uint8)mx;
}

//v1.01h9: the EXT trigger in the roll (0x2050 / 0x3050). The logger stream has no trigger, so the level of the EXT pin
//(read 0x28 bit 0, the generator pin is an input with EXT) is read with each column of the waiting record and the edge
//of the setting starts it. The columns of one main loop pass are made at once, so the edge is placed on the first
//column of the pass after it and a pulse shorter than a pass can be missed: fine from about 1 s/div (a column every
//20 ms or more). An exact start would need the FPGA to latch the ring position at the edge.

static int rollf_ext_fired(void)
{
  int32 lvl, prev = rollf_ext_prev;

  fpga_write_cmd(0x28);
  lvl = fpga_read_byte() & 0x01;

  rollf_ext_prev = lvl;

  if(prev < 0)
    return(0);

  return(scopesettings.triggeredge ? ((prev == 1) && (lvl == 0)) : ((prev == 0) && (lvl == 1)));
}

//A new column at the end of the record (the oldest overwritten when the ring is full); 1 when it was kept
static uint32 rollf_add(uint8 c1, uint8 c2)
{
  //v1.00z1: the test on the column codes against the trigger level code (scopesettings.triggerlevel, as the FPGA
  //compares in the normal time base) with the hysteresis of Settings > Display > Trigger position: rising arms on a
  //column below level - H and fires on the first column at or above the level, falling the other way round (H = 0:
  //a plain crossing). The screen height test of v1.00z0 kept below.
#if 0
  PCHANNELSETTINGS tc = (scopesettings.triggerchannel == 1) ? &scopesettings.channel2 : &scopesettings.channel1;
  int32 level = scopesettings.triggerverticalposition;
  int32 cur;

  if(rollf.state == ROLLF_DONE)
    return(0);

  //The trigger channel's column as a screen height (as the trigger pointer)
  tc->tracebuffer[ROLLF_SCRATCH] = (tc == &scopesettings.channel1) ? c1 : c2;
  cur = 448 - scope_get_y_sample(tc, ROLLF_SCRATCH);

  if(rollf.state == ROLLF_WAIT)
  {
    int crossed = (rollf.prev >= 0) &&
                  (scopesettings.triggeredge ? ((rollf.prev >= level) && (cur < level)) : ((rollf.prev < level) && (cur >= level)));

    rollf.prev = cur;

    if(!crossed)
      return(0);

    rollf.state = ROLLF_RUN;
    triggerlong = 1;
    scope_run_stop_text();
  }

  rollf.prev = cur;
#endif
  int32 level = scopesettings.triggerlevel;
  int32 h     = scopesettings.trighyst;
  int32 cur   = (scopesettings.triggerchannel == 1) ? c2 : c1;

  if(rollf.state == ROLLF_DONE)
    return(0);

  if(rollf.state == ROLLF_WAIT)
  {
    int fired = 0;

    //v1.01h9: EXT (0x2050 / 0x3050): the level of the pin read with every column
    if(scopesettings.triggerchannel > 1)
      fired = rollf_ext_fired();
#if 0     //v1.01h9: the edge of the setting also on inverted columns
    if(scopesettings.triggeredge == 0)
#endif
    else if(trig_edge_screen() == 0)     //v1.01h9: the edge of the columns on the screen
    {
      if(cur < (level - h))
        rollf.armed = 1;
      else if(rollf.armed && (cur >= level))
        fired = 1;
    }
    else
    {
      if(cur >= (level + h))
        rollf.armed = 1;
      else if(rollf.armed && (cur < level))
        fired = 1;
    }

    if(!fired)
      return(0);

    rollf.state = ROLLF_RUN;
    triggerlong = 1;
    display_set_screen_buffer((uint16 *)maindisplaybuffer);
    scope_run_stop_text();
  }

  scopesettings.channel1.tracebuffer[rollf.head] = c1;
  scopesettings.channel2.tracebuffer[rollf.head] = c2;

  //v1.00z5: the column's extremes (rollf_peak)
  rollf_pmin[0][rollf.head] = rollf_cpk[0][0];
  rollf_pmax[0][rollf.head] = rollf_cpk[0][1];
  rollf_pmin[1][rollf.head] = rollf_cpk[1][0];
  rollf_pmax[1][rollf.head] = rollf_cpk[1][1];

  if(++rollf.head >= rollf.len)
    rollf.head = 0;

  if(rollf.count < rollf.len)
    rollf.count++;

  //A full Single / Normal record
#if 0     //v1.01i0: + EXT with the pin (0x2050 / 0x3050), Single did not stop there
  if((scopesettings.triggermode != 0) && (scopesettings.triggerchannel <= 1) && (rollf.count == rollf.len))
#endif
  if((scopesettings.triggermode != 0) && ((scopesettings.triggerchannel <= 1) || FPGA_IS_153F_PORT()) && (rollf.count == rollf.len))
  {
    if(scopesettings.triggermode == 1)
    {
      rollf.state = ROLLF_DONE;
      scopesettings.runstate = 0;
      triggerlong = 0;
      scope_run_stop_text();

      if(scopesettings.rightmenustate == 0)
        scope_run_stop_button(0);
    }
    else
    {
      rollf.head  = 0;
      rollf.count = 0;
      rollf.prev  = -1;
      rollf.armed = 0;
      rollf.state = ROLLF_WAIT;
      triggerlong = 0;
      display_set_screen_buffer((uint16 *)maindisplaybuffer);
      scope_run_stop_text();
    }
  }

  return(1);
}

//Draw a roll record: len the ring length, start the place of the oldest column, count the columns, view the columns
//right of the shown part. The trace area with grid, both channels, pointers and cursors, and the record scroll box
//with the whole record.
//v1.00z5: peak 1 when the min / max ring belongs to the record (live), for the Peak / Pro band. Then the REFs taken in
//the roll and the measurements of the shown part.
static int32 roll_y(PCHANNELSETTINGS s, uint8 code)
{
  s->tracebuffer[ROLLF_SCRATCH] = code;
  return(scope_get_y_sample(s, ROLLF_SCRATCH));
}

static void roll_draw_refs(void);

static void roll_draw_record(uint32 len, uint32 start, uint32 count, uint32 view, uint32 peak)
{
  PCHANNELSETTINGS ch[2] = { &scopesettings.channel1, &scopesettings.channel2 };
  uint32 vis, first, i, c, k, k0, k1, p, mode;
  int32  x0, y, ly = 0, wx = 4, ww = 723, mn, mx, yt, yb, pt = 0, pb = 0;
  uint16 color;

  if(view > count)
    view = count;

  vis   = ((count - view) < ROLLF_COLS) ? (count - view) : ROLLF_COLS;
  first = count - view - vis;
  x0    = ROLLF_X_LAST - (int32)vis + 1;

  //v1.00z7: the roll REF set in the slots (also in the viewer of a saved roll file)
  scope_refset_sync();

  rolld.len   = len;
  rolld.start = start;
  rolld.first = first;
  rolld.vis   = vis;
  rolld.peak  = (uint8)peak;

  mode = scope_roll_trace_mode();

  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 48, 730, 432);

  if((!scopesettings.waveviewmode) || (scopesettings.gridenable))
    scope_draw_grid();

  for(c = 0; c < 2; c++)
  {
    if(!ch[c]->enable)
      continue;

#if 0     //v1.01f1: no clipping colour in the roll
    display_set_fg_color((c == 0) ? CHANNEL1_COLOR : CHANNEL2_COLOR);
#endif
    //v1.01f1: red while a clipped column of the live record can be on the screen, as the normal time base
    if(ch[c]->ADoverload && !scopesettings.waveviewmode)
      display_set_fg_color(RED_COLOR);
    else
      display_set_fg_color((c == 0) ? CHANNEL1_COLOR : CHANNEL2_COLOR);

    //v1.00z5: Peak / Pro: every column a vertical line from its lowest to its highest sample, joined to the previous
    //column (no gaps on steep edges) as Peak in the normal time base; Pro in 3/8 of the colour with the means over it
    if((mode == 2) || (mode == 3))
    {
      color = displaydata.fg_color;

      if(mode == 3)
        displaydata.fg_color = ((color >> 2) & 0x39E7) + ((color >> 3) & 0x18E3);

      for(i = 0; i < vis; i++)
      {
        p  = (start + first + i) % len;
        mn = roll_y(ch[c], rollf_pmax[c][p]);     //screen y of the highest sample (top)
        mx = roll_y(ch[c], rollf_pmin[c][p]);     //and of the lowest (bottom)
        yt = mn;
        yb = mx;

        if(i)
        {
          if(yt > pb) yt = pb;
          if(yb < pt) yb = pt;
        }

        if(mode == 3)
          display_draw_vert_line(x0 + i, yt, yb);
        else
          scope_trace_line(x0 + i, yt, x0 + i, yb);

        pt = mn;
        pb = mx;
      }

      displaydata.fg_color = color;

      if(mode == 2)
        continue;
    }

    for(i = 0; i < vis; i++)
    {
      p = (start + first + i) % len;
      y = scope_get_y_sample(ch[c], p);

      //v1.00z1: with the Line width (1 / 2 px) of the ACQ menu
      //v1.00z5: Dots: only the column means
      if(i && (mode != 1))
        scope_trace_line(x0 + i - 1, ly, x0 + i, y);
      else
        scope_trace_pixel(x0 + i, y);

      ly = y;
    }
  }

  //v1.00z5: the REFs taken in the roll
  roll_draw_refs();

  //The scroll box (its frame is drawn by scope_draw_grid): the whole record, the shown part bright
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(3, 453, 724, 18);

  if(count)
  {
    wx = 4 + (int32)(((uint64)first * 723) / count);
    ww = (int32)(((uint64)vis * 723) / count);

    if(ww < 5)
      ww = 5;

    for(c = 2; c-- > 0; )
    {
      if(!ch[c]->enable)
        continue;

      for(i = 0; i < 723; i++)
      {
        k0 = (uint32)(((uint64)i * count) / 723);
        k1 = (uint32)(((uint64)(i + 1) * count) / 723);

        if(k1 <= k0)
          k1 = k0 + 1;

        if(k1 > count)
          k1 = count;

        mn = 255;
        mx = 0;

        for(k = k0; k < k1; k++)
        {
          int32 v = ch[c]->tracebuffer[(start + k) % len];

          if(v < mn) mn = v;
          if(v > mx) mx = v;
        }

        if(mx < mn)
          continue;

        display_set_fg_color((((int32)(4 + i) >= wx) && ((int32)(4 + i) < (wx + ww))) ? ((c == 0) ? CHANNEL1_COLOR : CHANNEL2_COLOR) : ((c == 0) ? 0x007F7F00 : 0x00007F7F));
        display_draw_vert_line(4 + i, 469 - ((mx * 14) / 255), 469 - ((mn * 14) / 255));
      }
    }

    display_set_fg_color(WHITE_COLOR);
    display_draw_rect(wx, 455, ww, 14);
  }

  scope_draw_pointers();
  scope_draw_time_cursors();
  scope_draw_volt_cursors();
  scope_display_cursor_measurements();

  //v1.00z5: the measurement tiles of the shown part
  scope_roll_measurements();

  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(0, 48, 730, 432);

  //As the old roll: a saved roll picture / waveform
  disp_have_trigger = 1;
  disp_first_sample = count;
}

static uint32 rollf_start(void)
{
  return((rollf.head + rollf.len - rollf.count) % rollf.len);
}

static void rollf_draw(void)
{
  if(rollf.len)
    roll_draw_record(rollf.len, rollf_start(), rollf.count, rollf.view, 1);
}

//v1.00z0: a saved roll file in the viewer: columns 0 .. rollview_count - 1, oldest first
void scope_roll_view_draw(void)
{
  roll_draw_record(MAX_SAMPLE_BUFFER_SIZE, 0, rollview_count, rollview_view, 0);
}

void scope_roll_view_set(uint32 count, uint32 view)
{
  rollview_count = (count > ROLLF_MAXLEN) ? ROLLF_MAXLEN : count;
  rollview_view  = (view > rollview_count) ? 0 : view;
}

//v1.00z0: the live record of the port roll is held (STOP) or in use: 1 when the roll draws the trace area itself
uint32 scope_roll_live(void)
{
  return(FPGA_IS_153F_PORT() && scopesettings.long_mode && !scopesettings.waveviewmode);
}

//v1.00z0: from scope_preset_values in the long time base mode on the port: RUN starts a new record (as the old roll
//cleared its sweep), STOP keeps the record and draws it again (a moved trace or pointer)
//v1.00z1: no new record here any more (a moved trace or trigger pointer during RUN wiped up to 16000 columns): the record
//is only drawn again; a new one comes with RUN (scope_roll_restart), a changed time base, Memory or trigger setting
void scope_roll_preset(void)
{
  //if(scopesettings.runstate)
  //  rollf_reset();

  rollf_draw();
}

//v1.00z1: RUN pressed: a new record at the next pass
void scope_roll_restart(void)
{
  rollf.len = 0;
}

//v1.00z1: the roll's own screen: the live logger roll of the port or a saved logger roll record in the viewer (things
//of the normal time base without meaning there are dimmed / hidden)
uint32 scope_roll_ui(void)
{
  return((FPGA_IS_153F_PORT() && scopesettings.long_mode && !scopesettings.waveviewmode) ||
         (scopesettings.waveviewmode && scopesettings.long_mode && rollview_count));
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00z5: the drawing mode in the roll. A column holds 2 x wpc (8 .. 200) samples, so Auto and Sin x are Peak as in the
//normal time base with more than one sample per pixel. Peak / Pro need the min / max ring, which only the live record
//has (a saved roll file holds the means): Linear there. Hi-Res is the line of the means (a column is their mean).
uint32 scope_roll_trace_mode(void)
{
  uint32 m = scopesettings.ACQ_trace;
  uint32 peak = !(scopesettings.waveviewmode && rollview_count);

  if((m == TRACE_MODE_AUTO) || (m == TRACE_MODE_SINX))
    m = 2;

  if(((m == 2) || (m == 3)) && !peak)
    m = 0;

  return(m);
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00z5: REF in the roll. CHx -> REF in the roll takes the shown columns (oldest first from index 0, at most 723) and
//marks the REF in its sample1 (not used by REFs otherwise, saved with the REF file): ROLL_REF_MAGIC | time base << 16 |
//columns. Such a REF is drawn in the roll one column per pixel with its newest column at the right edge (as it was
//shown when taken, whatever the time base now) and is not drawn in the normal time base; a REF of the normal time base
//is not drawn in the roll (other time axis).
#define ROLL_REF_MAGIC  0x52000000
#define ROLL_REF_MASK   0xFF000000

uint32 scope_ref_is_roll(PCHANNELSETTINGS ref)
{
  return((ref->sample1 & ROLL_REF_MASK) == ROLL_REF_MAGIC);
}

static uint32 roll_ref_cols(PCHANNELSETTINGS ref)
{
  uint32 n;

  if(!scope_ref_is_roll(ref))
    return(0);

  n = ref->sample1 & 0xFFFF;

  return((n > ROLLF_COLS) ? ROLLF_COLS : n);
}

void scope_roll_ref_copy(PCHANNELSETTINGS dest, PCHANNELSETTINGS src)
{
  uint32 i;

  dest->sample1 = 0;

  if(!scope_roll_ui() || ((src != &scopesettings.channel1) && (src != &scopesettings.channel2)) || !rolld.len)
    return;

  for(i = 0; i < rolld.vis; i++)
    dest->tracebuffer[i] = src->tracebuffer[(rolld.start + rolld.first + i) % rolld.len];

  dest->sample1 = ROLL_REF_MAGIC | ((scopesettings.timeperdiv & 0xFF) << 16) | rolld.vis;
}

static PCHANNELSETTINGS roll_ref(uint32 r, uint32 *on)
{
  switch(r)
  {
    case 0:  *on = scopesettings.ref1; return(&scopesettings.ch_ref1);
    case 1:  *on = scopesettings.ref2; return(&scopesettings.ch_ref2);
    case 2:  *on = scopesettings.ref3; return(&scopesettings.ch_ref3);
    case 3:  *on = scopesettings.ref4; return(&scopesettings.ch_ref4);
    case 4:  *on = scopesettings.ref5; return(&scopesettings.ch_ref5);
    case 5:  *on = scopesettings.ref6; return(&scopesettings.ch_ref6);
    case 6:  *on = scopesettings.ref7; return(&scopesettings.ch_ref7);
    default: *on = scopesettings.ref8; return(&scopesettings.ch_ref8);
  }
}

static void roll_draw_refs(void)
{
  PCHANNELSETTINGS ref;
  uint32 r, on, n, i;
  int32  x0, y, ly = 0;

  for(r = 0; r < 8; r++)
  {
    ref = roll_ref(r, &on);
    n   = roll_ref_cols(ref);

    if(!on || !n)
      continue;

    display_set_fg_color(ref->color);
    x0 = ROLLF_X_LAST - (int32)n + 1;

    for(i = 0; i < n; i++)
    {
      y = scope_get_y_sample(ref, i);

      if(i)
        scope_trace_line(x0 + i - 1, ly, x0 + i, y);
      else
        scope_trace_pixel(x0, y);

      ly = y;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00z5: MEASURES in the roll, from the shown columns (or the columns of a roll REF chosen as the source). Vmax / Vmin
//(and Vpp, Vp) from the lowest / highest single sample of the columns in the live record, from the column means in a
//saved roll file; Vavg and Vrms from the column means. Frequency, period, time + / - and duty from the crossings of the
//column means (hysteresis as the normal readout), only when the shown part holds at least two whole periods of at least
//4 columns each and the signal is more than a few codes high; "xxx" otherwise. Time in 10 us units for
//scope_print_value (scale m), frequency in 10 uHz units (scale m).
static void roll_measure(PCHANNELSETTINGS s, const uint8 *buf, uint32 len, uint32 start, uint32 n, const uint8 *pmn, const uint8 *pmx, uint32 tpd)
{
  uint32 i, p, v, sum = 0, sq = 0, state, zc = 0, hs = 0, hd = 0, ls = 0, ld = 0, prev = 0, colus;
  int32  mmn = 255, mmx = 0, pkmn = 255, pkmx = 0, c, thr, hi, lo, d;
  uint64 htq, ltq, pq;

  s->frequencyvalid = 0;

  for(i = 0; i < n; i++)
  {
    p = (start + i) % len;
    v = buf[p];
    sum += v;
    d = (int32)v - 128;
    sq += (uint32)(d * d);

    if((int32)v < mmn) mmn = v;
    if((int32)v > mmx) mmx = v;

    if(pmn)
    {
      if(pmn[p] < pkmn) pkmn = pmn[p];
      if(pmx[p] > pkmx) pkmx = pmx[p];
    }
  }

  if(!pmn)
  {
    pkmn = mmn;
    pkmx = mmx;
  }

#if 0     //v1.01f1: without the DC offset shift (the trace adds it, so Vavg / Vmax / Vmin were off with a DC offset)
  s->min      = pkmn;
  s->max      = pkmx;
  s->average  = sum / n;
  s->rms      = isqrt(sq / n);
  s->peakpeak = pkmx - pkmn;
  s->center   = (pkmx + pkmn) / 2;
#endif
  //v1.01f1: the DC offset shift in whole codes (rounded), as fpga_read_adc_data adds it; rms about the zero line
  {
    int32  sh = (channel_dc_shift16(s) + 8) >> 4;
    int32  avg = (int32)(sum / n);
    uint64 sq2;

    //sum of (v - 128 + sh)^2 = sq + 2 sh sum(v - 128) + n sh^2
    sq2 = (uint64)((int64)sq + (2 * (int64)sh * ((int64)sum - (128 * (int64)n))) + ((int64)n * sh * sh));

    s->min      = pkmn + sh;
    s->max      = pkmx + sh;
    s->average  = avg + sh;
    s->rms      = isqrt((uint32)(sq2 / n));
    s->peakpeak = pkmx - pkmn;
    s->center   = ((pkmx + pkmn) / 2) + sh;
  }

  //Frequency from the means
  if((tpd >= ROLLF_TBS) || ((mmx - mmn) < 6))
    return;

  c   = (mmx + mmn) / 2;
  thr = ((mmx - mmn) / 10) + 2;
  hi  = c + thr;
  lo  = c - thr;
  state = (buf[start % len] > hi) ? 1 : 0;

  for(i = 0; i < n; i++)
  {
    v = buf[(start + i) % len];

    if(((int32)v > hi) && (state == 0))
    {
      state = 1;

      if(zc) { ls += i - prev; ld++; }

      prev = i;
      zc++;
    }
    else if(((int32)v < lo) && (state == 1))
    {
      state = 0;

      if(zc) { hs += i - prev; hd++; }

      prev = i;
      zc++;
    }
  }

  //Two whole periods: 5 crossings (2 high and 2 low times)
  if((zc < 5) || !hd || !ld)
    return;

  htq = ((uint64)hs << 16) / hd;
  ltq = ((uint64)ls << 16) / ld;
  pq  = htq + ltq;

  if(pq < (4 << 16))
    return;

  //Column period in us = wpc x 2 (divider + 1) x 5 ns
  colus = (rollf_wpc[tpd] * (rollf_div[tpd] + 1)) / 100;

  s->hightime   = (uint32)((htq * colus) / (10 << 16));
  s->lowtime    = (uint32)((ltq * colus) / (10 << 16));
  s->periodtime = s->hightime + s->lowtime;
  s->frequency  = (uint32)((100000000000ULL << 16) / (pq * colus));

  if(s->periodtime)
    s->frequencyvalid = 1;
}

static void roll_measure_side(uint32 side)
{
  PCHANNELSETTINGS ch = side ? &scopesettings.channel2 : &scopesettings.channel1;
  PCHANNELSETTINGS ref;
  uint32 src  = side ? scopesettings.source2_measures : scopesettings.source1_measures;
  uint32 hide = side ? scopesettings.hide_values_CH2 : scopesettings.hide_values_CH1;
  uint32 on, n, r, any = ch->enable;
  uint32 x = side ? 366 : 5;

  for(r = side * 4; r < (side * 4) + 4; r++)
  {
    roll_ref(r, &on);
    any |= on;
  }

  if(!any || hide)
    return;

  if((src >= 1) && (src <= 4))
  {
    ref = roll_ref((side * 4) + src - 1, &on);
    n   = roll_ref_cols(ref);

    if(!n)
      return;

    roll_measure(ref, ref->tracebuffer, MAX_SAMPLE_BUFFER_SIZE, 0, n, 0, 0, (ref->sample1 >> 16) & 0xFF);
    scope_roll_meas = 1;
    scope_display_channel_measurements(ref, scopesettings.measuresstate[side], x, ref->color);
    scope_roll_meas = 0;
    return;
  }

  if(!rolld.vis)
    return;

  roll_measure(ch, ch->tracebuffer, rolld.len, rolld.start + rolld.first, rolld.vis,
               rolld.peak ? rollf_pmin[side] : 0, rolld.peak ? rollf_pmax[side] : 0, scopesettings.timeperdiv);
  scope_roll_meas = 1;
  scope_display_channel_measurements(ch, scopesettings.measuresstate[side], x, side ? CHANNEL2_COLOR : CHANNEL1_COLOR);
  scope_roll_meas = 0;
}

void scope_roll_measurements(void)
{
  if(scopesettings.xymodedisplay)
    return;

  roll_measure_side(0);
  roll_measure_side(1);
}

//v1.00z0: the record in the order of the file: the ring turned so that the oldest column is at index 0 (three reversals,
//no extra memory), for SAVE WAVE; *count / *view for the file
static void roll_reverse(uint8 *b, uint32 from, uint32 to)
{
  uint8 t;

  while((from + 1) < to)
  {
    to--;
    t = b[from];
    b[from] = b[to];
    b[to] = t;
    from++;
  }
}

void scope_roll_linearize(uint32 *count, uint32 *view)
{
  uint32 s;
  uint8 *b[2] = { scopesettings.channel1.tracebuffer, scopesettings.channel2.tracebuffer };
  int    c;

  *count = 0;
  *view  = 0;

  if(!scope_roll_live() || !rollf.len || !rollf.count)
    return;

  s = rollf_start();

  if(s)
  {
    for(c = 0; c < 2; c++)
    {
      roll_reverse(b[c], 0, s);
      roll_reverse(b[c], s, rollf.len);
      roll_reverse(b[c], 0, rollf.len);

      //v1.00z5: the min / max ring stays in step with the means
      roll_reverse(rollf_pmin[c], 0, s);
      roll_reverse(rollf_pmin[c], s, rollf.len);
      roll_reverse(rollf_pmin[c], 0, rollf.len);
      roll_reverse(rollf_pmax[c], 0, s);
      roll_reverse(rollf_pmax[c], s, rollf.len);
      roll_reverse(rollf_pmax[c], 0, rollf.len);
    }

    //The oldest column is at 0 now; when full the next column overwrites it
    rollf.head = rollf.count % rollf.len;
  }

  *count = rollf.count;
  *view  = rollf.view;
}

//v1.00z0: the thumbnail of a roll save: the shown part (newest shown column at the right) in thumbnail columns 3 .. 169
//(as screen x 4 .. 726); returns 0 when there is no logger roll record
uint32 scope_roll_thumbnail(PTHUMBNAILDATA td)
{
  uint32 len, start, count, view, t;
  int32  x, idx, y, newest;

  if(scopesettings.waveviewmode && rollview_count)
  {
    len = MAX_SAMPLE_BUFFER_SIZE; start = 0; count = rollview_count; view = rollview_view;
  }
  else if(scope_roll_live() && rollf.len && rollf.count)
  {
    len = rollf.len; start = rollf_start(); count = rollf.count; view = rollf.view;
  }
  else
    return(0);

  newest = (int32)count - 1 - (int32)view;
  td->disp_xstart = 0;
  td->disp_xend   = 0;

  for(t = 3; t <= 169; t++)
  {
    x = (t * 42899) / 10000;

    if(x < ROLLF_X_FIRST) x = ROLLF_X_FIRST;
    if(x > ROLLF_X_LAST)  x = ROLLF_X_LAST;

    idx = newest - (ROLLF_X_LAST - x);

    if(idx < 0)
      continue;

    if(!td->disp_xstart)
      td->disp_xstart = t;

    td->disp_xend = t;

    if(scopesettings.channel1.enable)
    {
      y = scope_get_y_sample(&scopesettings.channel1, (start + idx) % len);
      if(y < 47) y = 47;
      td->channel1data[t - 3] = (uint8)(((y - 47) * 10000) / 42210);
    }

    if(scopesettings.channel2.enable)
    {
      y = scope_get_y_sample(&scopesettings.channel2, (start + idx) % len);
      if(y < 47) y = 47;
      td->channel2data[t - 3] = (uint8)(((y - 47) * 10000) / 42210);
    }
  }

  return(1);
}

//v1.00z0: a touch in the record scroll box with a roll record: after STOP (live) or in a saved roll file the shown part
//follows the finger (the window centred on it); 0 when it is not a roll record to scroll
uint32 scope_roll_slider_touch(void)
{
  uint32 viewer = scopesettings.waveviewmode && rollview_count;
  uint32 live   = scope_roll_live() && !scopesettings.runstate && rollf.len && rollf.count;
  uint32 count, vis;
  int32  centre, first;

  if(!viewer && !live)
    return(0);

  count = viewer ? rollview_count : rollf.count;
  vis   = (count < ROLLF_COLS) ? count : ROLLF_COLS;

  while(havetouch)
  {
    centre = (int32)((((int32)xtouch - 4) * (int64)count) / 723);
    first  = centre - (int32)(vis / 2);

    if(first < 0)
      first = 0;

    if(first > (int32)(count - vis))
      first = (int32)(count - vis);

    if(viewer)
    {
      rollview_view = count - vis - (uint32)first;
      scope_roll_view_draw();
    }
    else
    {
      rollf.view = count - vis - (uint32)first;
      rollf_draw();
    }

    tp_i2c_read_status();
  }

  return(1);
}

#if 0     //v1.01a0: replaced by the pass with the FPGA's window processing below
void scope_roll_logger_pass(void)
{
  uint32 tpd = scopesettings.timeperdiv, gap, k, added = 0;
  int32  n, v;
  uint8 *w;
  int32  c1a = scopesettings.channel1.adc1compensation, c1b = scopesettings.channel1.adc2compensation;
  int32  c2a = scopesettings.channel2.adc1compensation, c2b = scopesettings.channel2.adc2compensation;

  if(!scopesettings.runstate || (tpd >= ROLLF_TBS))
  {
    fpga_logger_stop(1);
    return;
  }

  //Trigger settings, time base or record length changed, or RUN after a Single record: a new record
  if((rollf.state == ROLLF_DONE) || !rollf.len || (rollf.cfg[0] != scopesettings.triggermode) || (rollf.cfg[1] != scopesettings.triggerchannel) ||
     (rollf.cfg[2] != scopesettings.triggeredge) || (rollf.cfg[3] != tpd) || (rollf.cfglen != rollf_length()))
  {
    rollf_reset();
    added = 1;
  }

  //Running: the newest columns are shown
  rollf.view = 0;

  if(!fpga_logger_running())
  {
    if(fpga_logger_start(rollf_div[tpd]))
    {
      //The stream does not start: stop, so the screen does not stand still without a word
      scopesettings.runstate = 0;
      scope_run_stop_text();

      if(scopesettings.rightmenustate == 0)
        scope_run_stop_button(0);

      return;
    }

    //The time between is not on the trace
    rollf.prev = -1;
    rollf_col_clear();     //v1.00z5
  }

  for(k = 0; k < 4; k++)
  {
    n = fpga_logger_read(rollf_words, 2048, &gap);

    if(n < 0)
      break;

    if(gap)
    {
      rollf.prev = -1;
      rollf_col_clear();     //v1.00z5
      continue;
    }

    if(n == 0)
      break;

    for(w = rollf_words; n > 0; n--, w += 4)
    {
      rollf.sum[0] += w[0];
      rollf.sum[1] += w[1];
      rollf.sum[2] += w[2];
      rollf.sum[3] += w[3];

      //v1.00z5: the extremes of the single samples (each core corrected as the normal readout: core A = adc1, B = adc2)
      v = w[0] + c1b; if(v < rollf.cmin[0]) rollf.cmin[0] = v; if(v > rollf.cmax[0]) rollf.cmax[0] = v;
      v = w[1] + c1a; if(v < rollf.cmin[0]) rollf.cmin[0] = v; if(v > rollf.cmax[0]) rollf.cmax[0] = v;
      v = w[2] + c2b; if(v < rollf.cmin[1]) rollf.cmin[1] = v; if(v > rollf.cmax[1]) rollf.cmax[1] = v;
      v = w[3] + c2a; if(v < rollf.cmin[1]) rollf.cmin[1] = v; if(v > rollf.cmax[1]) rollf.cmax[1] = v;

      if(++rollf.nw == rollf_wpc[tpd])
      {
        rollf_peak(&scopesettings.channel1, 0);
        rollf_peak(&scopesettings.channel2, 1);

        added |= rollf_add(rollf_code(&scopesettings.channel1, rollf.sum[0], rollf.sum[1], rollf.nw),
                           rollf_code(&scopesettings.channel2, rollf.sum[2], rollf.sum[3], rollf.nw));
        rollf_col_clear();
      }
    }
  }

  if(added)
    rollf_draw();
}

#endif

//v1.01a0: the logger roll with the FPGA's own window processing (0x2050 / 0x3050, 0x56 / 0x53): every logger word
//covers a window of N = divider + 1 raw samples at 200 MSa/s (both cores; twice the words of the sample skipping, so
//2 x wpc words per column, the column period stays). Peak / Pro (and Auto, Sin x): peak detect, a word holds { max, min }
//of its window, so a column has the lowest / highest of ALL samples of its time (no glitch lost); the column mean is
//the mean of the words' (min + max) / 2. Linear / Dots / Hi-Res: boxcar (K = 1), a word holds the sum of its window
//>> shift, so the column mean is the mean of all samples (no aliasing, less noise) and min / max are those of the
//word means. A change of the mode during RUN starts a new record. The sample skipping pass of v1.00z5 is kept below.
static uint8 rollf_hw = 0;          //what the running stream delivers: FLOG_SKIP / FLOG_PEAK / FLOG_BOXCAR
static uint8 rollf_hw_shift = 0;    //boxcar output shift
static uint32 rollf_hw_n = 1;       //raw samples per word

static uint32 rollf_hw_wanted(void)
{
  uint32 m = scope_roll_trace_mode();

  return(((m == 2) || (m == 3)) ? FLOG_PEAK : FLOG_BOXCAR);
}

//The column mean as a code: corrected with the mean of the two cores' compensations (a window has samples of both),
//clipped and inverted as rollf_code
static uint8 rollf_code_hw(PCHANNELSETTINGS s, uint32 sum, uint32 n)
{
  int32 v;

  if(rollf_hw == FLOG_PEAK)
    v = (int32)((sum + n) / (2 * n));
  else
    v = (int32)((((uint64)sum << rollf_hw_shift) + (((uint64)rollf_hw_n * n) / 2)) / ((uint64)rollf_hw_n * n));

  v += (s->adc1compensation + s->adc2compensation) / 2;

  if(v < 0)   v = 0;
  if(v > 255) v = 255;

  if(s->invert)
  {
    v = 256 - v;     //v1.01h9: mirrored about code 128 (was 255 - v), 0 clipped to 255

    if(v > 255)
      v = 255;
  }

  return((uint8)v);
}

void scope_roll_logger_pass(void)
{
  uint32 tpd = scopesettings.timeperdiv, gap, k, added = 0, hw, wpc, c, lo, hi, x;
  int32  n, v, comp[2];
  uint8 *w;
  int32  c1a = scopesettings.channel1.adc1compensation, c1b = scopesettings.channel1.adc2compensation;
  int32  c2a = scopesettings.channel2.adc1compensation, c2b = scopesettings.channel2.adc2compensation;

  if(!scopesettings.runstate || (tpd >= ROLLF_TBS))
  {
    fpga_logger_stop(1);
    return;
  }

  hw = rollf_hw_wanted();

  //Trigger settings, time base or record length changed, RUN after a Single record, or the other window processing: a
  //new record (and the stream started again for it)
  if((rollf.state == ROLLF_DONE) || !rollf.len || (rollf.cfg[0] != scopesettings.triggermode) || (rollf.cfg[1] != scopesettings.triggerchannel) ||
     (rollf.cfg[2] != scopesettings.triggeredge) || (rollf.cfg[3] != tpd) || (rollf.cfglen != rollf_length()) ||
     (fpga_logger_running() && (rollf_hw != hw)))
  {
    if(fpga_logger_running() && (rollf_hw != hw))
      fpga_logger_stop(0);

    rollf_reset();
    added = 1;
  }

  //Running: the newest columns are shown
  rollf.view = 0;

  if(!fpga_logger_running())
  {
    if(fpga_logger_start(rollf_div[tpd], hw))
    {
      //The stream does not start: stop, so the screen does not stand still without a word
      scopesettings.runstate = 0;
      scope_run_stop_text();

      if(scopesettings.rightmenustate == 0)
        scope_run_stop_button(0);

      return;
    }

    rollf_hw       = (uint8)hw;
    rollf_hw_n     = fpga_logger_window(rollf_div[tpd]);
    rollf_hw_shift = (uint8)fpga_logger_shift(rollf_hw_n);

    //The time between is not on the trace
    rollf.prev = -1;
    rollf_col_clear();     //v1.00z5
  }

  wpc     = (rollf_hw == FLOG_SKIP) ? rollf_wpc[tpd] : (2 * rollf_wpc[tpd]);
  comp[0] = (c1a + c1b) / 2;
  comp[1] = (c2a + c2b) / 2;

  for(k = 0; k < 4; k++)
  {
    n = fpga_logger_read(rollf_words, 2048, &gap);

    if(n < 0)
      break;

    if(gap)
    {
      rollf.prev = -1;
      rollf_col_clear();     //v1.00z5
      continue;
    }

    if(n == 0)
      break;

    for(w = rollf_words; n > 0; n--, w += 4)
    {
      if(rollf_hw == FLOG_SKIP)
      {
        rollf.sum[0] += w[0];
        rollf.sum[1] += w[1];
        rollf.sum[2] += w[2];
        rollf.sum[3] += w[3];

        //v1.00z5: the extremes of the single samples (each core corrected as the normal readout: core A = adc1, B = adc2)
        v = w[0] + c1b; if(v < rollf.cmin[0]) rollf.cmin[0] = v; if(v > rollf.cmax[0]) rollf.cmax[0] = v;
        v = w[1] + c1a; if(v < rollf.cmin[0]) rollf.cmin[0] = v; if(v > rollf.cmax[0]) rollf.cmax[0] = v;
        v = w[2] + c2b; if(v < rollf.cmin[1]) rollf.cmin[1] = v; if(v > rollf.cmax[1]) rollf.cmax[1] = v;
        v = w[3] + c2a; if(v < rollf.cmin[1]) rollf.cmin[1] = v; if(v > rollf.cmax[1]) rollf.cmax[1] = v;

        //v1.01f1: ADC clipping on the raw codes of every core
        for(c = 0; c < 4; c++)
        {
          if(w[c] == 0)   rollf_clip_col[c >> 1] |= 1;
          if(w[c] == 255) rollf_clip_col[c >> 1] |= 2;
        }
      }
      else
      {
        //Lanes per channel: w[0] / w[2] the high byte (0x21 / 0x23), w[1] / w[3] the low byte (0x20 / 0x22)
        for(c = 0; c < 2; c++)
        {
          hi = w[c * 2];
          lo = w[(c * 2) + 1];

          if(rollf_hw == FLOG_PEAK)
          {
            //{ max, min } of the window's raw codes
            rollf.sum[c * 2] += hi + lo;

            v = (int32)lo + comp[c]; if(v < rollf.cmin[c]) rollf.cmin[c] = v;
            v = (int32)hi + comp[c]; if(v > rollf.cmax[c]) rollf.cmax[c] = v;

            //v1.01f1: ADC clipping: the raw window minimum / maximum at the rails
            if(lo == 0)   rollf_clip_col[c] |= 1;
            if(hi == 255) rollf_clip_col[c] |= 2;
          }
          else
          {
            //Boxcar: the window sum >> shift; the word's mean code for min / max
            x = (hi << 8) | lo;
            rollf.sum[c * 2] += x;

            v = (int32)(((x << rollf_hw_shift) + (rollf_hw_n / 2)) / rollf_hw_n) + comp[c];
            if(v < rollf.cmin[c]) rollf.cmin[c] = v;
            if(v > rollf.cmax[c]) rollf.cmax[c] = v;

            //v1.01f1: ADC clipping: the raw mean of the window within half a code of a rail (1/16 code)
            {
              uint32 m16 = (uint32)((((uint64)x << (rollf_hw_shift + 4)) + (rollf_hw_n / 2)) / rollf_hw_n);

              if(m16 <= 8)                 rollf_clip_col[c] |= 1;
              if(m16 >= ((255 << 4) - 8))  rollf_clip_col[c] |= 2;
            }
          }
        }
      }

      if(++rollf.nw == wpc)
      {
        rollf_peak(&scopesettings.channel1, 0);
        rollf_peak(&scopesettings.channel2, 1);

        if(rollf_hw == FLOG_SKIP)
          added |= rollf_add(rollf_code(&scopesettings.channel1, rollf.sum[0], rollf.sum[1], rollf.nw),
                             rollf_code(&scopesettings.channel2, rollf.sum[2], rollf.sum[3], rollf.nw));
        else
          added |= rollf_add(rollf_code_hw(&scopesettings.channel1, rollf.sum[0], rollf.nw),
                             rollf_code_hw(&scopesettings.channel2, rollf.sum[2], rollf.nw));

        rollf_clip_column();     //v1.01f1
        rollf_col_clear();
      }
    }
  }

  if(added)
    rollf_draw();
}

//v1.00z6: a REF moved up / down in the logger roll (move_refN_position): the record is drawn again with it (live: also
//after STOP, a saved roll file in the viewer as well); outside the roll the normal display loop draws it
void scope_roll_ref_moved(void)
{
  if(!scope_roll_ui())
    return;

  if(scopesettings.waveviewmode)
    scope_roll_view_draw();
  else
    rollf_draw();
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.00z7: two REF sets, one of the normal time base and one of the logger roll (live roll or a saved roll file in the
//viewer, scope_roll_ui). The slots ch_ref1..8 / ref1..8_tracebuffer / ref1..8 always hold the set of the mode in use;
//the other set waits here. scope_refset_sync (main loop) swaps them when the mode changes, so each mode gets back its
//own REFs and their on / off states. The normal set keeps its whole buffers (16382 bytes), the roll set only its
//columns (ROLLF_COLS). The on / off states of both sets are saved with the settings (normal set in the old places,
//roll set as a bit mask at OTHER_REFROLL_OFFSET); with REF on startup the roll set's files come from \ref_roll\.
static struct
{
  CHANNELSETTINGS s;
  uint8 on;
} refset_bak[8];

#define REFSET_BYTES    (UINT32_SAMPLE_BUFFER_SIZE * 4)     //the size of ref1..8_tracebuffer

static uint8 refset_norm_data[8][REFSET_BYTES];
static uint8 refset_roll_data[8][ROLLF_COLS];
static uint8 refset_roll  = 0;      //1: the roll set is in the slots
static uint8 refset_ready = 0;      //refset_bak[].s set up from the slots

static uint8 *refset_flag(uint32 r)
{
  switch(r)
  {
    case 0:  return(&scopesettings.ref1);
    case 1:  return(&scopesettings.ref2);
    case 2:  return(&scopesettings.ref3);
    case 3:  return(&scopesettings.ref4);
    case 4:  return(&scopesettings.ref5);
    case 5:  return(&scopesettings.ref6);
    case 6:  return(&scopesettings.ref7);
    default: return(&scopesettings.ref8);
  }
}

static uint8 *refset_buf(uint32 r)
{
  switch(r)
  {
    case 0:  return((uint8 *)ref1_tracebuffer);
    case 1:  return((uint8 *)ref2_tracebuffer);
    case 2:  return((uint8 *)ref3_tracebuffer);
    case 3:  return((uint8 *)ref4_tracebuffer);
    case 4:  return((uint8 *)ref5_tracebuffer);
    case 5:  return((uint8 *)ref6_tracebuffer);
    case 6:  return((uint8 *)ref7_tracebuffer);
    default: return((uint8 *)ref8_tracebuffer);
  }
}

//The waiting set starts as an empty copy of the slots (colours, calibration), no REF data, its on states kept
static void refset_setup(void)
{
  uint32 r, on;

  if(refset_ready)
    return;

  for(r = 0; r < 8; r++)
  {
    memcpy(&refset_bak[r].s, roll_ref(r, &on), sizeof(CHANNELSETTINGS));
    refset_bak[r].s.sample1 = 0;
    memset(refset_norm_data[r], 128, REFSET_BYTES);
    memset(refset_roll_data[r], 128, ROLLF_COLS);
  }

  refset_ready = 1;
}

static void refset_swap(void)
{
  CHANNELSETTINGS t;
  PCHANNELSETTINGS s;
  uint8  *tb, *b, *f, on;
  PDISPLAYPOINTS tp;
  uint32 r, dummy;

  refset_setup();

  for(r = 0; r < 8; r++)
  {
    s  = roll_ref(r, &dummy);
    b  = refset_buf(r);
    f  = refset_flag(r);
    tb = s->tracebuffer;
    tp = s->tracepoints;

    //Settings and on state (the slot keeps its own buffer pointers)
    memcpy(&t, s, sizeof(CHANNELSETTINGS));
    memcpy(s, &refset_bak[r].s, sizeof(CHANNELSETTINGS));
    memcpy(&refset_bak[r].s, &t, sizeof(CHANNELSETTINGS));
    s->tracebuffer = tb;
    s->tracepoints = tp;

    on = *f;
    *f = refset_bak[r].on;
    refset_bak[r].on = on;

    //Data
    if(!refset_roll)
    {
      //normal -> roll
      memcpy(refset_norm_data[r], b, REFSET_BYTES);
      memcpy(b, refset_roll_data[r], ROLLF_COLS);
    }
    else
    {
      //roll -> normal
      memcpy(refset_roll_data[r], b, ROLLF_COLS);
      memcpy(b, refset_norm_data[r], REFSET_BYTES);
    }
  }

  //v1.01k1: the REF lengths and trigger indices go with their set
  scope_ref_len_swap();

  refset_roll ^= 1;
}

void scope_refset_sync(void)
{
  if((scope_roll_ui() ? 1 : 0) != refset_roll)
    refset_swap();
}

//On / off state of REF r (0..7) of the normal (roll = 0) or the roll set, for saving the settings
uint8 scope_refset_get(uint32 roll, uint32 r)
{
  if(roll == refset_roll)
    return(*refset_flag(r));

  return(refset_bak[r].on);
}

//After the settings were loaded: the slots' on states are those of the normal set, mask the roll set's
void scope_refset_loaded(uint32 mask)
{
  uint32 r;
  uint8  on;

  for(r = 0; r < 8; r++)
  {
    on = (mask >> r) & 1;

    if(refset_roll)
    {
      //The roll set is in the slots: the loaded normal states go to the waiting set
      refset_bak[r].on = *refset_flag(r);
      *refset_flag(r) = on;
    }
    else
      refset_bak[r].on = on;
  }
}

//REF on startup: the roll set's files (\ref_roll\N.ref, only those there) into the roll set
void scope_refset_load_roll_files(void)
{
  char   name[16] = "\\ref_roll\\0.ref";
  uint32 r, was = refset_roll;

  if(!was)
    refset_swap();

  for(r = 0; r < 8; r++)
  {
    name[10] = '1' + r;

    if(f_stat(name, 0) == FR_OK)
    {
      view_ref_roll_force = 1;
      scope_load_REFx_item_file(r + 1);
      view_ref_roll_force = 0;
    }
  }

  if(!was)
    refset_swap();
}
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01c5: the decoder (v1.01a2 .. v1.01c4: I2C, UART, SPI, 1-Wire, LIN, CAN button, List, window, chip files) was here; it is
//moved to decoder.c / decoder.h without a change
//----------------------------------------------------------------------------------------------------------------------------------
