//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"

#include "menu.h"
#include "test.h"
#include "ccu_control.h"
#include "spi_control.h"
#include "timer.h"
#include "interrupt.h"
#include "display_control.h"
#include "fpga_control.h"
#include "touchpanel.h"
#include "power_and_battery.h"
#include "DS3231.h"

#include "fnirsi_1013d_scope.h"
#include "display_lib.h"
#include "scope_functions.h"
#include "statemachine.h"

#include "sd_card_interface.h"
#include "ff.h"

#include "usb_interface.h"
#include "cdc_class.h"
#include "PC_interface.h"

#include "arm32.h"

#include "variables.h"

#include <string.h>

//----------------------------------------------------------------------------------------------------------------------------------

extern IRQHANDLERFUNCION interrupthandlers[];

//----------------------------------------------------------------------------------------------------------------------------------

//Start guard for builds loaded through the "#FEL" USB command. See DEV_FEL_SESSION_GUARD in variables.h

#define BOOT_CHOICE_OFFSET       0x1F        //Byte in the display configuration sector the bootloader reads
#define BOOT_CHOICE_MENU         4           //Show the boot menu with peco selected
#define BOOT_CHOICE_FEL          2           //Go straight to FEL mode

#define DEV_SESSION_TIMEOUT      30000       //Milliseconds to wait for the first USB command

static uint8  dev_session_pending  = 0;
static uint32 dev_session_deadline = 0;

//Put a leftover FEL boot choice on the SD card back to the boot menu
static void restore_boot_choice(void)
{
  uint8 *config = (uint8 *)0x81BFFC00;

  if((sd_card_read(DISPLAY_CONFIG_SECTOR, 1, config) == SD_OK) && (config[BOOT_CHOICE_OFFSET] == BOOT_CHOICE_FEL))
  {
    config[BOOT_CHOICE_OFFSET] = BOOT_CHOICE_MENU;
    sd_card_write(DISPLAY_CONFIG_SECTOR, 1, config);
  }
}

static void dev_session_end(void)
{
  dev_session_pending = 0;
  restore_boot_choice();
  watchdog_stop();
}

void dev_session_confirm(void)
{
  if(dev_session_pending)
  {
    dev_session_end();
  }
}

static void dev_session_poll(void)
{
  if(dev_session_pending)
  {
    watchdog_feed();

    //Nobody on the USB side: carry on as a normal standalone start
    if(timer0_get_ticks() > dev_session_deadline)
    {
      dev_session_end();
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

int main(void)
{
  //Initialize data in BSS section
  memset(&BSS_START, 0, &BSS_END - &BSS_START);

#if DEV_FEL_SESSION_GUARD
  //Cover the whole start, also the part before the SD card can tell how the build was started
  watchdog_start();
#endif

  //Initialize the clock system
  sys_clock_init();

  //Instead of full memory management just the caches enabled
  arm32_icache_enable();
  arm32_dcache_enable();

  //Clear the interrupt variables
  memset(interrupthandlers, 0, 256);

  //Setup timer interrupt
  timer0_setup();

  //Setup power monitoring
  power_interrupt_init();

  //Setup battery monitoring
  battery_check_init();

  //Enable interrupts only once. In the original code it is done on more then one location.
  arm32_interrupt_enable();

  //Initialize SPI for flash (PORT C + SPI0)
  sys_spi_flash_init();

  //Initialize FPGA (PORT E)
  fpga_init();

  //Turn off the display brightness
  fpga_set_backlight_brightness(0x0000);

  //Initialize display (PORT D + DEBE)
  sys_init_display(SCREEN_WIDTH, SCREEN_HEIGHT, (uint16 *)maindisplaybuffer);

  //Setup the display library for the scope hardware
  scope_setup_display_lib();

  //Setup and check SD card on file system being present
  if(f_mount(&fs, "0", 1))
  {
    //Show SD card error message on failure
    //Set max screen brightness
    fpga_set_backlight_brightness(0xEA60);

    //Clear the display
    display_set_fg_color(BLACK_COLOR);
    display_fill_rect(0, 0, 800, 480);

    //Display the message in red
    display_set_fg_color(RED_COLOR);
    display_set_font(&font_3);
    display_text(30, 50, "SD ERROR");

#if DEV_FEL_SESSION_GUARD
    //Without the card there is no boot choice to come back to, so no point in resetting
    watchdog_stop();
#endif

    //On error just hang
    while(1);
  }

  //Load the display configuration sector into its fixed place in memory. On a normal start
  //the bootloader has already done this, but a build loaded over FEL starts without it, and
  //the boot menu settings code reads this copy and writes it back to the card as a whole.
  //A boot choice of 2 means the "#FEL" USB command asked for FEL mode. Bootloaders before
  //v0.9 leave that value in place, which would send every following start into FEL, so it
  //has to be put back to 4 (show the boot menu, peco selected), the firmware's own default:
  //right here, or with the start guard once the PC is heard (see variables.h).
#if DEV_FEL_SESSION_GUARD
  {
    uint8 *config = (uint8 *)0x81BFFC00;

    if((sd_card_read(DISPLAY_CONFIG_SECTOR, 1, config) == SD_OK) && (config[BOOT_CHOICE_OFFSET] == BOOT_CHOICE_FEL))
    {
      //Started through "#FEL": keep the FEL boot choice and the watchdog until the PC is heard
      dev_session_pending  = 1;
      dev_session_deadline = timer0_get_ticks() + DEV_SESSION_TIMEOUT;
      watchdog_feed();
    }
    else
    {
      //Any other start: a reset would not lead back to FEL, so the watchdog has no use
      watchdog_stop();
    }
  }
#else
  restore_boot_choice();
#endif

#if DEV_TEST_HANG_AT_START
  while(1);
#endif

  load_picture("scope.bmp");

  //Setup the touch panel interface
  tp_i2c_setup();

#ifndef USE_TP_CONFIG
#ifdef SAVE_TP_CONFIG
  //Save the touch panel configuration to be save
  save_tp_config();
#endif
#endif

  //Load configuration data from FLASH
  scope_load_configuration_data();

#if DEV_FORCE_SERIAL_MODE
  //Development build: always start in USB serial mode (see variables.h). Only the value
  //in memory is changed here; it reaches flash only if the settings get saved later.
  USB_CH340 = 1;
#endif

  //Setup the USB interface
  usb_device_init();

  //Serial active sent HELLO message
  //if(USB_CH340==1) {SendString("Fnirsi 1013D"); ch340Send('\n');}
  
  //ch340Send('A');
 
  //Enable or disable the channels based on the scope loaded settings
  fpga_set_channel_enable(&scopesettings.channel1);
  fpga_set_channel_enable(&scopesettings.channel2);

  //Set the volts per div for each channel based on the loaded scope settings
  fpga_set_channel_voltperdiv(&scopesettings.channel1);
  fpga_set_channel_voltperdiv(&scopesettings.channel2);

  //Set the channels AC or DC coupling based on the loaded scope settings
  fpga_set_channel_coupling(&scopesettings.channel1);
  fpga_set_channel_coupling(&scopesettings.channel2);
  
  //Enable something in the FPGA
  fpga_enable_system();
  
  fpga_set_sample_rate(scopesettings.samplerate);       //Short time base  
          //Setup the trigger system in the FPGA based on the loaded scope settings
  if(scopesettings.long_mode)  fpga_set_long_timebase(scopesettings.timeperdiv);
    else fpga_set_time_base(scopesettings.timeperdiv);  //Send the time base command for the longer settings
      //Set the sample rate that belongs to the selected time per div setting
    //scopesettings.samplerate = time_per_div_sample_rate[scopesettings.timeperdiv];  

  fpga_set_trigger_channel();
  fpga_set_trigger_edge();
  fpga_set_trigger_level();
  fpga_set_trigger_mode();

  //Set the trace offsets in the FPGA
  fpga_set_channel_offset(&scopesettings.channel1);
  fpga_set_channel_offset(&scopesettings.channel2);

  //Some initialization of the FPGA??. Data written with command 0x3C
  //fpga_set_battery_level();      //Only called here and in hardware check
  
  //Set screen brightness
  fpga_set_translated_brightness();
  
  //load_picture("scope.bmp");
  timer0_delay(3000);//2000
  
  //View message if load a default configuration in case of settings
  if (restore) scope_setup_restore_screen();
  
  //Set battery level to max for next calculations
  scopesettings.batterychargelevel = 20;    
  
  //Set the user value screen brightness
  scope_set_maxlight(scopesettings.maxlight);       //1 set max, 0 user value
  
  //Setup the main parts of the screen
  scope_setup_main_screen();
  
  //Modification on 09-03-2022. Begin
  //Clear the sample memory
  //memset(channel1tracebuffer, 128, sizeof(channel1tracebuffer));
  //memset(channel2tracebuffer, 128, sizeof(channel2tracebuffer));
  
  memset(channel1tracebufferAVG, 128, sizeof(channel1tracebufferAVG));
  memset(channel2tracebufferAVG, 128, sizeof(channel2tracebufferAVG));
   
  //Set the number of samples in use
  scopesettings.nofsamples  = SAMPLES_PER_ADC;
  scopesettings.samplecount = SAMPLE_COUNT;
  
  //Show initial trace data. When in NORMAL or SINGLE mode the display needs to be drawn because otherwise if there is no signal it remains black
  //if set long time base, no drawn.
  //if(!scopesettings.long_mode) scope_display_trace_data();
  //else scope_preset_long_mode();
  
  //scopesettings.display_data_done = 1
  
  //Switch to RUN
  //scopesettings.runstate = 1;//ok
  //scopesettings.display_data_done = 1;
  
  //scopesettings.batterychargelevel = 20;    //set battery level to max for next calculations
  
  //Flag READY to start convert
  scopesettings.display_data_done = 1;
  scopesettings.conversion_done = 0;
  havetouch = 0;
  
  scope_preset_values();
  
  ini_SysParam();
   
  //Wait until the analog part start
  timer0_delay(50);
  
  //only test and set calibration value, on setings menu
  //dc_shift_cal=1;
  
  //timerH=1000;
/*
   scopesettings.ref1 = 0;
  scopesettings.ref2 = 0;
  scopesettings.ref3 = 0;
  scopesettings.ref4 = 0;
  scopesettings.ch_ref1.enable = 0; scopesettings.ch_ref2.enable = 0; scopesettings.ch_ref3.enable = 0; scopesettings.ch_ref4.enable = 0;
 */
  

  scopesettings.ch_ref1.color = REF1_COLOR;
  scopesettings.ch_ref2.color = REF2_COLOR;
  scopesettings.ch_ref3.color = REF3_COLOR;
  scopesettings.ch_ref4.color = REF4_COLOR;
  scopesettings.ch_ref5.color = REF5_COLOR;
  scopesettings.ch_ref6.color = REF6_COLOR;
  scopesettings.ch_ref7.color = REF7_COLOR;
  scopesettings.ch_ref8.color = REF8_COLOR;
  
  //scope_open_measures_menu();
  //while(1);
  
  
        
/*
   scopesettings.channel1.ref1 = 0;
  scopesettings.channel1.ref2 = 0;
  scopesettings.channel1.ref3 = 0;
  scopesettings.channel1.ref4 = 0;
  
  scopesettings.channel2.ref1 = 0;
  scopesettings.channel2.ref2 = 0;
  scopesettings.channel2.ref3 = 0;
  scopesettings.channel2.ref4 = 0;
 */
    
       //scope_open_keyboard_menu();
  
  //Monitor the battery, process and display trace data and handle user input until power is switched off
  while(1)
  {
    //Handle the touch panel input
    //touch_handler();
    
             //usb_ch340_send_text("CH340 mode ready\r\n");
    
    //Monitor the battery status
    battery_check_status();
    
    //Handle the touch panel input
    //touch_handler();
    
    
 //-****************************************************************************   
    //scope_test_longbase_value();
  
    //scope_test_ADoffset_value();    //view values for ad offset min max center p2p
    //scope_test_calibration_value();
    
    //scope_test_trigerposition_value();
    
    //Serial active sent HELLO message
    //if(USB_CH340==1) {SendString("Fnirsi 1013D"); ch340Send('\n');}

/*
      int usb_ready = 0;
        if (usb_device_state == USB_STATE_ENABLED && !usb_ready)
    {
        usb_ready = 1;
        usb_ch340_send_text("#OK,CONNECTED\n");
        usb_ch340_send_text("V1.3.0C MOD V9B4\n");
    }
 */
 
    
    if ((USB_CH340 == 1) && dev_mode) usb_CDC_send_text("Fnirsi 1013D CH340 mode ready\r\n");
    
    //usb_ch340_process_rx();
    
    //scope_test_TP();
//     scope_open_keyboard_menu();
   // while(1){
 
  //handle_generator_menu_touch();
//    }
  //-***************************************************************************
  //Select the mode 1-Long time base or 0-short time base
  if(scopesettings.long_mode)
    {
        scope_get_long_timebase_data();
    }
    else
    {   //Long memory mode, trigger is the beginning buffer
        //----------------------long memory mode --------------------------------------------------------
        if(scopesettings.long_memory)
        {
           
            
        }
        //--------------------- short mode --------------------
        else
        //Standard memory mode, trigger is the middle buffer
        {
            scopesettings.samplemode = 1;//1
            
            
            //Go through the trace data and display the trace data
            scope_acquire_trace_data();
             
        }
    }
    
    //--------------------------------------------------------------------------
    
    //Check developer mode and show DEV_mode on the screen
    if (dev_mode)
    {
      display_set_fg_color(RED_COLOR);
      display_set_font(&font_2);
      display_text(670, 50, "DEV mode");
      
      scope_test_trigerposition_value();
    }
    
    
    usb_CDC_receive_callback();

    dev_session_poll();
    
    //--------------------------------------------------------------------------
    
    //Handle the touch panel input
    touch_handler();
    
    //--------------------------------------------------------------------------    
    
    //READ and show RTC time
    if (!(timerRTC)&&(onoffRTC))
    {
      timerRTC=500;
      //Reading time and date of DS3231
      readtime(); 
      //Set color the background
      display_set_fg_color(BLACK_COLOR);
      //Fill the time background //x , y , sirka, vyska
      display_fill_rect(TIME_TEXT_XPOS, TIME_TEXT_YPOS, TIME_TEXT_WIDTH, TIME_TEXT_HEIGHT);
      //Show time on the screen
      display_set_fg_color(WHITE_COLOR);
      display_set_font(&font_2);
      display_text(TIME_TEXT_XPOS, TIME_TEXT_YPOS, buffertime);
    }
    
    //--------------------------------------------------------------------------
  }//end While(1);
}//end main
//----------------------------------------------------------------------------------------------------------------------------------
