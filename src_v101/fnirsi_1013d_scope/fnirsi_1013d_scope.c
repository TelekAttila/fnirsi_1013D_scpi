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
#include "spectrum.h"
#include "bode.h"
#include "statemachine.h"

#include "sd_card_interface.h"
#include "ff.h"

#include "usb_interface.h"
#include "cdc_class.h"
#include "PC_interface.h"
#include "remote.h"

#include "arm32.h"
#if 0 //v1.01l8: the whole DRAM is cached, the ranges are not needed
#include "logic_analyzer.h"     //v1.01l7: la_buf_cache_range, la_summ_range
#endif

#include "variables.h"

#include <string.h>

//----------------------------------------------------------------------------------------------------------------------------------

extern IRQHANDLERFUNCION interrupthandlers[];

#if USE_MMU_DCACHE
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01l7: MMU with the D-cache. Without the MMU the ARM926 does not use the D-cache: every data access (also the stack)
//costs about 90 CPU cycles (LA 16 M samples: summaries 2.9 s, I2C decoding 14 s). The table maps the whole 4 GB 1:1 in
//1 MB sections as before (same addresses, no access checks: domain 0 client, AP = full access). Everything is
//non-cacheable and non-bufferable as today (strongly ordered: registers, SRAM with the vectors, DRAM), except the
//sections of: the LA sample buffer and summaries, the photo buffers (screen copy, PNG tables / output) and the stacks
//(0x81FB0000 .. 0x82000000). These are cached WRITE-THROUGH (C = 1, B = 0): the DRAM is always up to date, so the display
//engine (reads the frame buffers by itself) and every other reader see the same data. Nothing but the CPU writes into
//the DRAM: the SD card (sd_send_data: FIFO by the CPU), USB device and host (FIFO by the CPU), FPGA (port by the CPU), so
//no part of the cache can hold old data and no invalidation is needed. A DMA into the DRAM added later must invalidate
//the cached range after it (mcr p15, 0, addr, c7, c6, 1 per 32 byte line) or stay outside the cached sections.

static uint32 mmu_table[4096] __attribute__((aligned(16384)));     //one word per 1 MB section, 16 KB

//v1.01m1: the address of the table for the diagnostics (CPU / MMU: compared with the TTB the MMU uses)
uint32 mmu_table_address(void)
{
  return((uint32)mmu_table);
}

#define MMU_SECTION      0x00000C12     //section (bits 1..0 = 10), bit 4 = 1, AP = 11 (full access), domain 0, C = B = 0
#define MMU_WT           0x00000008     //C = 1, B = 0: cached write-through

//The 1 MB sections that hold start .. end - 1 cached write-through
static void mmu_cache_range(uint32 start, uint32 end)
{
  uint32 i;

  if(end <= start)
    return;

  for(i = start >> 20; i <= ((end - 1) >> 20); i++)
    mmu_table[i] |= MMU_WT;
}

//v1.01l8: the whole DRAM cached write-through. l7 (only the buffers and stacks) was slower: with the MMU on, the ARM926
//I-cache also follows the C bit of the section, so the code in the non-cached DRAM ran without the I-cache (before l7,
//with the MMU off, the I-cache took every address as cacheable). The DRAM is 0x80000000 .. 0x81FFFFFF (32 MB: code, data,
//BSS, frame buffers, LA buffer, configuration 0x81BFFC00, stacks). Registers, SRAM (vectors at 0) and the rest stay
//non-cached. Nothing but the CPU writes the DRAM (SD, USB, FPGA by the CPU; the display only reads it; the bootloader /
//FEL write before the start, the caches are invalidated before the MMU goes on) and no code is copied to run elsewhere
//(the vectors are copied to the SRAM at 0 by start.s before main, the SRAM is not cached).
#define MMU_DRAM_START   0x80000000
#define MMU_DRAM_END     0x82000000

static void mmu_setup(void)
{
#if 0 //v1.01l8: the whole DRAM
  uint32 i, s, e;
#endif
  uint32 i;     //v1.01l8

  //1:1, nothing cached
  for(i = 0; i < 4096; i++)
    mmu_table[i] = (i << 20) | MMU_SECTION;

#if 0 //v1.01l8: the whole DRAM (the code too, else the I-cache does not work)
  //LA sample buffer (BSS_END .. at most 16 MB below 0x81B00000), LA summaries, photo buffers, stacks
  la_buf_cache_range(&s, &e);
  mmu_cache_range(s, e);
  la_summ_range(&s, &e);
  mmu_cache_range(s, e);
  shot_cache_range(&s, &e);
  mmu_cache_range(s, e);
  mmu_cache_range(0x81FB0000, 0x82000000);
#endif
  mmu_cache_range(MMU_DRAM_START, MMU_DRAM_END);     //v1.01l8

  __asm__ __volatile__
  (
    "mov r0, #0\n"
    "mcr p15, 0, r0, c7, c7, 0\n"      //invalidate the I- and D-cache
    "mcr p15, 0, r0, c7, c10, 4\n"     //drain the write buffer
    "mcr p15, 0, r0, c8, c7, 0\n"      //invalidate the TLBs
    "mcr p15, 0, %0, c2, c0, 0\n"      //translation table base
    "mov r0, #1\n"
    "mcr p15, 0, r0, c3, c0, 0\n"      //domain 0 client (the AP bits count), the others no access
    :
    : "r" (mmu_table)
    : "r0", "memory"
  );
}
#endif

//----------------------------------------------------------------------------------------------------------------------------------

//Remote control: start guard for builds loaded through the "#FEL" USB command. See DEV_FEL_SESSION_GUARD in variables.h

#define BOOT_CHOICE_OFFSET       0x1F        //Byte in the display configuration sector the boot loader reads
#define BOOT_CHOICE_MENU         4           //Show the boot menu with the scope selected
#define BOOT_CHOICE_FEL          2           //Go straight to FEL mode

#define DEV_SESSION_TIMEOUT      30000       //Milliseconds to wait for the first USB command

static uint8  dev_session_pending  = 0;
static uint32 dev_session_deadline = 0;

//Put a FEL boot choice left on the SD card by the "#FEL" command back to the boot menu. Boot loaders
//before v0.9 leave the value in place, which would send every following start into FEL.
//Only the card is changed here, not the copy of the sector the boot loader left in memory.
static void restore_boot_choice(void)
{
  static uint8 sector[512];

  if((sd_card_read(DISPLAY_CONFIG_SECTOR, 1, sector) == SD_OK) && (sector[BOOT_CHOICE_OFFSET] == BOOT_CHOICE_FEL))
  {
    sector[BOOT_CHOICE_OFFSET] = BOOT_CHOICE_MENU;
    sd_card_write(DISPLAY_CONFIG_SECTOR, 1, sector);
  }
}

#if DEV_FEL_SESSION_GUARD
static void dev_session_end(void)
{
  dev_session_pending = 0;
  restore_boot_choice();
  watchdog_stop();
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
#endif

void dev_session_confirm(void)
{
#if DEV_FEL_SESSION_GUARD
  if(dev_session_pending)
  {
    dev_session_end();
  }
#endif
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

#if 0 //v1.01l7: with the MMU (USE_MMU_DCACHE), else the D-cache does nothing
  //Instead of full memory management just the caches enabled
  arm32_icache_enable();
  arm32_dcache_enable();
#endif
#if USE_MMU_DCACHE
  //v1.01l7: the section table (after the BSS clear, it is in the BSS), then the caches and the MMU
  mmu_setup();
  arm32_icache_enable();
  arm32_dcache_enable();
  arm32_mmu_enable();
#else
  //Instead of full memory management just the caches enabled
  arm32_icache_enable();
  arm32_dcache_enable();
#endif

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

#if 0 //v1.01d4: the scope never talks to the SPI flash, keep PC0..PC3 free for the FPGA (JTAG / SPI) instead
  //Initialize SPI for flash (PORT C + SPI0)
  sys_spi_flash_init();
#endif

  //Put PC0..PC3 in a safe state: inputs (hi-Z), pull-up on PC1 (CS / TMS)
  sys_spi_pins_safe();

  //Initialize FPGA (PORT E)
  fpga_init();
  
  //Read version firmware in FPGA
  fpga_get_version();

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

#if DEV_FEL_SESSION_GUARD
  //Development build. It is loaded over FEL, so the boot loader has not put the display configuration
  //sector into its fixed place in memory; the boot settings code writes that copy back to the card as a
  //whole, so it is loaded here. A boot choice of 2 in it means the "#FEL" USB command asked for FEL mode:
  //then the choice and the watchdog stay until the PC is heard (see variables.h).
  {
    uint8 *config = (uint8 *)0x81BFFC00;

    if((sd_card_read(DISPLAY_CONFIG_SECTOR, 1, config) == SD_OK) && (config[BOOT_CHOICE_OFFSET] == BOOT_CHOICE_FEL))
    {
      dev_session_pending  = 1;
      dev_session_deadline = timer0_get_ticks() + DEV_SESSION_TIMEOUT;
      watchdog_feed();

      //The copy in memory carries the choice the card gets back when the guard ends
      config[BOOT_CHOICE_OFFSET] = BOOT_CHOICE_MENU;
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

  //v1.01c3: is there a clock chip (ACK and valid time registers)
  rtc_probe();
  //if (dev_mode)
#if DEV_FORCE_SERIAL_MODE
  //Development build: always start in USB serial mode (see variables.h). Only the value
  //in memory is changed here; it reaches the card only if the settings get saved later.
  USB_CH340 = 1;
#endif

  //Setup the USB interface
  usb_device_init();
   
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
  fpga_set_holdoff();          //v1.00x3: trigger hold-off (FPGA 0x2050 only)
  fpga_set_trigger_hysteresis();   //v1.00x9: trigger hysteresis (FPGA 0x2050 only)
  fpga_set_adc_capture(fpgasettings.adc_capsel);   //v1.00y1: calibrated ADC capture stages (FPGA 0x2050 only)

  //Set the trace offsets in the FPGA
  fpga_set_channel_offset(&scopesettings.channel1);
  fpga_set_channel_offset(&scopesettings.channel2);
  
  fpga_on_off_generator();
  
  //Set screen brightness
  fpga_set_translated_brightness();
  
  //load picture startup logo
#if 0 //v1.01f6: switch in Settings > Startup > Boot
  load_picture("scope.bmp");
#endif
  if(!scopesettings.startpic_off)
    load_picture("scope.bmp");

  
  //View message if load a default configuration in case of settings
#if DEV_KEEP_FOREIGN_SETTINGS
  //Development build: no notice that waits for a touch, the scope is driven over USB with nobody at the
  //screen. USB commands are answered during that wait, but the start is not finished then (record length 0).
#else
  if (restore) scope_setup_restore_screen();
#endif
  
  //Set battery level to max for next calculations
  scopesettings.batterychargelevel = 20;    
  
  //Set the user value screen brightness
  scope_set_maxlight(scopesettings.maxlight);       //1 set max, 0 user value
  
  //Setup the main parts of the screen
  scope_setup_main_screen();
  
  memset(channel1tracebufferAVG, 128, sizeof(channel1tracebufferAVG));
  memset(channel2tracebufferAVG, 128, sizeof(channel2tracebufferAVG));
   
  scopesettings.samplecount = fpgasettings.totalsamples;//SAMPLE_COUNT;
  scopesettings.nofsamples = fpgasettings.totalsamples/2;

  //v1.00x4: a saved record length longer than this FPGA's memory goes down to the longest that fits
  if(scopesettings.samplecount > fpga_max_samples())
  {
    fpga_limit_record_length();
    calculate_trigger_position_mem();
  }

  //Flag READY to start convert
  scopesettings.display_data_done = 1;
  scopesettings.conversion_done = 0;
  havetouch = 0;
  
  scope_preset_values();
  
  ini_SysParam();
   
  //Wait until the analog part start
  timer0_delay(50);

  //v1.01i7: the list of the folders and files of the scope for the updater (Clean SD card), when the version changed
  scope_write_files_list();

  //v1.00z4: back to the spectrum or the frequency response view when switched off there (Start in last view)
  scope_start_last_view();
  

  //Monitor the battery, process and display trace data and handle user input until power is switched off
  while(1)
  {
    
    //Monitor the battery status
    battery_check_status();
    
  //v1.00z7: the REF set of the mode in use (normal time base or roll)
  scope_refset_sync();

  //v1.00z8: the trigger level text goes away 1.5 s after the last change
  scope_trigger_text_tick();

  //Select the mode 1-Long time base or 0-short time base
  if(scopesettings.long_mode)
    {
        //v1.00q6: the spectrum analyser has no record in the long time base mode, so it only shows a note
        if(spectrum_is_active()) spectrum_long_mode_note();
        //else scope_get_long_timebase_data();
        //v1.00y9: on the 0x153F port the roll comes from the FPGA streaming logger (the legacy reads are gone there)
        else if(FPGA_IS_153F_PORT()) scope_roll_logger_pass();
        else scope_get_long_timebase_data();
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
            
    }
    
    //--------------------------------------------------------------------------
    
    //v1.01f8: CDC (USB serial) commands are handled here, outside the USB interrupt
    usb_CDC_service();

#if DEV_FEL_SESSION_GUARD
    dev_session_poll();
#endif

    //Handle the touch panel input
    touch_handler();
    
    //--------------------------------------------------------------------------    
    
    
    //READ and show RTC time
    //if (!(timerRTC)&&(onoffRTC))
    if (!(timerRTC)&&(onoffRTC)&&(rtc_present))     //v1.01c3: the time on the screen only from a chip that answered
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
