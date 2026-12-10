//----------------------------------------------------------------------------------------------------------------------------------

#include "arm32.h"
#include "ccu_control.h"

#include "touchpanel.h"	    //add 0.025c
#include "dram_control.h"
#include "display_control.h"
//#include "spi_control.h"
#include "bl_display_lib.h"
#include "bl-uart.h"
#include "bl_fpga_control.h"
#include "bl_sd_card_interface.h"
#include "bl_variables.h"

#include <string.h>

// timer.h
#define WDOG_CTRL_REG          ((volatile uint32 *)(0x01C20CB0))
#define WDOG_CFG_REG           ((volatile uint32 *)(0x01C20CB4))
#define WDOG_MODE_REG          ((volatile uint32 *)(0x01C20CB8))

//void load_from_SDcard(uint32 address);
int32 load_from_SDcard(uint32 address);
void displey_time(void);
void delay_ms(uint32 ms);

//----------------------------------------------------------------------------------------------------------------------------------
// This code now works but needs a debug flag to disable the displaying of information
//
// There is a problem with the SD card code though when used with a specific 4GB card. Could be a speed issue
//----------------------------------------------------------------------------------------------------------------------------------
// The bootloader itself starts on sector 16, so in the package the firmware should be copied in from address 0x8000
//  to allow for 32KB boot loader
//----------------------------------------------------------------------------------------------------------------------------------

//#define DEBUG //for run like FEL on FEL, memory set to 1MB

#define UPDATE_PROGRAM_START_SECTOR    80
#define DSO_PROGRAM_START_SECTOR      750
#define DISPLAY_CONFIG_SECTOR         710

#define STARTUP_CONFIG_ADDRESS    (uint8*)0x81BFFC1F //value for default start firmware (0-pepco,1-fnirsi, 2-FEL, <3 skip menu)

//----------------------------------------------------------------------------------------------------------------------------------

//Buffer for reading header from SD card
unsigned char buffer[512];
unsigned int length;

uint32 waittime = 0;
uint32 time = 0;

uint32 load_ok = 0;
//----------------------------------------------------------------------------------------------------------------------------------

int main(void)
{
  unsigned int address = 0x80000000; 
  int choice = 0;
  int i,j;

  //Initialize the clock system
  sys_clock_init();
  
  #ifndef DEBUG
  //Initialize the internal DRAM
  sys_dram_init();
  #endif

  //Instead of full memory management just the caches enabled
  arm32_icache_enable();
  arm32_dcache_enable();
  
  //Initialize display (PORT D + DEBE)
  sys_init_display(SCREEN_WIDTH, SCREEN_HEIGHT, (uint16 *)maindisplaybuffer);
  
  //Setup the display lib
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_set_dimensions(SCREEN_WIDTH, SCREEN_HEIGHT);
  
  //Initialize FPGA (PORT E)
  fpga_init();
  
  //Got some time to spare
  //Wait until the 200 milliseconds have passed
  delay_ms(200);
  
  //Wait and make sure FPGA is ready
  //fpga_check_ready();   
  
  //Got some time to spare
  //Wait until the 1000 milliseconds have passed
  delay_ms(1000); 

  //Turn of the display brightness
  fpga_set_backlight_brightness(0x20);
  
  //Setup for error message display
  display_set_font(&font_0);
  
  //************* Display configuration reading and setting ********************
  
  //Initialize the SD card
  if(sd_card_init() != SD_OK)
  {
    display_set_fg_color(RED_COLOR);
    display_text(328, 300, "SD card init failed"); 

    //On error just frees
    while(1);
  }
  
  //Load the display configuration sector to DRAM before the startup screen program
  if(sd_card_read(DISPLAY_CONFIG_SECTOR, 1, (void *)0x81BFFC00) != SD_OK)
  {
    clear_screen();
          
    display_set_fg_color(RED_COLOR);
    display_text(190, 300, "SD card, Failed reading display configuration sector");
      
    //On error just frees
    while(1);
  }
  
  //Set display with load configuration from DRAM (SD card)
  set_display_config();
  
  //Display the text with yellow color
  display_set_fg_color(YELLOW_COLOR);
  //display_text(205, 430, "Many thanks to PECO, and small thanks to Atlan :)");
  //display_text(205, 430, "Many thanks to PECO, and small thanks to Atlan :)");
  display_text(224, 430, "Thanks to PECO, Atlan, CLAUDE AI and others.");
  
 //*****************************************************************************
   
  //Setup the touch panel interface
  tp_i2c_setup();
  havetouch = 0;
  xtouch = 0;
  ytouch = 0;
  
  //Scan the touch panel to see if there is user input
  //tp_i2c_read_status();
  
  //check SDcart startup settings
  uint8 *ptr = STARTUP_CONFIG_ADDRESS;
  choice = ptr[0];  //choice 1 for fnirsi firmware, 0 for peco firmware, 2 for FEL mode, 4 view choice menu
  //if ((choice > 3)||(havetouch == 1))  // choice>3 or touch detected view choice menu
  if (choice > 3)  // choice>3 view choice menu
  { choice &= 0x03; //choice 1 for fnirsi firmware, 0 for peco firmware, 2 for FEL mode
//------------------------------------------------------------------------------
  
    display_set_fg_color(LIGHTGREY_COLOR);
    //Fill the settings background
    display_fill_rect(40,  50, 122, 35);  //y55 d25 y52 d31
    display_fill_rect(340, 50, 130, 35);  
    display_fill_rect(620, 50, 138, 35); 
    display_fill_rect(360, 380, 80, 35); 
  
    //Set green rect on default settings
    display_set_fg_color(GREEN_COLOR);
    if(choice == 0) display_draw_rect(40,  50, 122, 35);  //PECO 40,  55, 122, 25
    //Set orange rect on default settings
    display_set_fg_color(ORANGE_COLOR);
    if(choice == 2) display_draw_rect(340, 50, 130, 35);  //FEL mode 340, 55, 130, 25
    //Set yellow rect on default settings
    display_set_fg_color(BLUE_COLOR);
    if(choice == 1) display_draw_rect(620, 50, 138, 35);  //UPDATE 620, 55, 138, 25
      
    display_set_fg_color(WHITE_COLOR);
    //Setup the choices texts
    display_text(50,  60, "PECO firmware");
    display_text(350, 60, "Start FEL mode");
    //display_text(665, 60, "Update");
    display_text(629, 60, "Update firmware");
    //display_text(630, 60, "FNIRSI firmware");
    display_text(377, 390, "Reboot");
  
    display_text(300, 150, "Reaming time to action:  s"); //Reaming time to action
    display_text( 40, 430, "BOOT fw "VERSION_STRING); 
    
    //Display the text with green color
    display_set_fg_color(GREEN_COLOR);
    display_text(300, 200, "Choices mode on the screen"); 
  
    waittime = 7000;  //~2s  //10500 is 5sec, 5500 2.5s 
  
    //Scan the touch panel to see if there is user input
    while(havetouch == 0) 
    //while(choice == 0)    
    {
        tp_i2c_read_status();
        if(havetouch == 1) waittime = 30000; //if touch increse time to 10sec
        havetouch = 0; 
      
        //Scan for where the touch is applied, PECO firmware - SDcart
        //if((xtouch >= 40) && (xtouch <= 160) && (ytouch >= 50) && (ytouch <= 90)) 
        if((xtouch >= 40) && (xtouch <= 160) && (ytouch >= 45) && (ytouch <= 95))  
        {   choice = 0; havetouch = 1; waittime = 1;
            //Display the button with green color
            display_set_fg_color(GREEN_COLOR);
            //Fill the settings background
            display_fill_rect(40,  50, 122, 35);  
            display_set_fg_color(LIGHTGREY_COLOR);
            //Fill the settings background
            display_draw_rect(340, 50, 130, 35);  //remove rect Start FEL mode
            display_draw_rect(620, 50, 138, 35);  //remove rect Update firmware
            display_set_fg_color(BLACK_COLOR);
            //Setup the choices texts
            display_text(50,  60, "PECO firmware");
        }
         
        //Scan for where the touch is applied, FEL mode - RAM
        if((xtouch >= 340) && (xtouch <= 470) && (ytouch >= 45) && (ytouch <= 95)) 
        {   choice = 2; havetouch = 1; waittime = 1;
            //Display the button with orange color
            display_set_fg_color(ORANGE_COLOR);
            //Fill the settings background
            display_fill_rect(340, 50, 130, 35);  
            display_set_fg_color(LIGHTGREY_COLOR);
            //Fill the settings background
            display_draw_rect(40,  50, 122, 35);  //remove rect PECO firmware
            display_draw_rect(620, 50, 138, 35);  //remove rect Update firmware
            display_set_fg_color(BLACK_COLOR);
            //Setup the choices texts
            display_text(350, 60, "Start FEL mode");
        }
          
        //Scan for where the touch is applied, Update firmware
        //if((xtouch >= 620) && (xtouch <= 760) && (ytouch >= 50) && (ytouch <= 90)) 
        if((xtouch >= 620) && (xtouch <= 760) && (ytouch >= 45) && (ytouch <= 95)) 
        {   choice = 1; havetouch = 1; waittime = 1;
            //Display the button with yellow color
            display_set_fg_color(BLUE_COLOR);
            //Fill the settings background
            display_fill_rect(620, 50, 138, 35); 
            display_set_fg_color(LIGHTGREY_COLOR);
            //Fill the settings background
            display_draw_rect(40,  50, 122, 35);  //remove rect PECO firmware
            display_draw_rect(340, 50, 130, 35);  //remove rect Start FEL mode
            display_set_fg_color(BLACK_COLOR);
            //Setup the choices texts
            //display_text(665, 60, "Update");
            display_text(630, 60, "Update firmware");
            //display_text(630, 60, "FNIRSI firmware");
        }
        
        //Scan for where the touch is applied, Reboot
        if((xtouch >= 360) && (xtouch <= 450) && (ytouch >= 385) && (ytouch <= 420))  
        {   //choice = 3; havetouch = 1; waittime = 1;
            //Display the button with red color
            display_set_fg_color(RED_COLOR);
            display_fill_rect(360, 380, 80, 35); 
            display_set_fg_color(LIGHTGREY_COLOR);
            //Fill the settings background
            display_draw_rect(40,  50, 122, 35); //remove rect PECO firmware
            display_draw_rect(340, 50, 130, 35);
            display_draw_rect(620, 50, 138, 35); //remove rect updater
            display_set_fg_color(WHITE_COLOR);
            //Setup the choices texts
            display_text(377, 390, "Reboot");
            
            //Clear the screen
            clear_screen();
            
            //Display the text with orange color
            display_set_fg_color(ORANGE_COLOR);
            display_text(375, 240, "REBOOT...");

            *WDOG_CFG_REG  = 1;                         //the whole system
            *WDOG_MODE_REG = (0 << 4) | 1;              //0.5 s, on
            *WDOG_CTRL_REG = (0xA57 << 1) | 1;          //start counting from now

            //Wait until the 500 milliseconds have passed
            delay_ms(2000); 
            
            //Still here: the watchdog did not reset
            //Display the text with red color
            display_set_fg_color(RED_COLOR);
            display_text(325, 270, "Restart did not work.");
            //Display the text with yellow color
            display_set_fg_color(YELLOW_COLOR);
            display_text(295, 290, "Switch the scope off and on.");
           
            *WDOG_MODE_REG = 0;
            while(1);
        } 
    
        displey_time();
             
    }// end while(havetouch == 0) 
  } //end if (choice>3)
  
  load_ok = 0;
  choice = choice & 3;    //mask view menu
  //Load the chosen program
  //***************************** SD CARD **************************************  
  if(choice == 0)
  {
    //Set the address to run the loaded main program
    if(load_from_SDcard(DSO_PROGRAM_START_SECTOR) == 0) load_ok = 1;
  }
  else if(choice == 1)
  {
    //Set the address to run the loaded updater program
    //load_from_SDcard(UPDATE_PROGRAM_START_SECTOR);
    if(load_from_SDcard(UPDATE_PROGRAM_START_SECTOR) == 0) load_ok = 1;
  }
  else if(choice == 2)
  {
    //Explicit FEL request (e.g. a "#FEL" USB command from the running scope firmware).
    //Immediately revert the saved choice back to the stable SD firmware (0), so that if
    //the build loaded over FEL afterwards hangs, the NEXT reset boots the known good SD
    //firmware instead of looping back into FEL again.
    uint8 *ptr2 = STARTUP_CONFIG_ADDRESS;
    ptr2[0] = 0;
    sd_card_write(DISPLAY_CONFIG_SECTOR, 1, (uint8 *)0x81BFFC00);
    //load_ok stays 0, falls through to the FEL branch below
  }
  //***************************** Reboot ************************************
  /*
  else if(choice == 3)
  {
  }
  */
  //********************************* FEL **************************************
  //else
  if(load_ok == 0)
  {
    //Clear the screen
    clear_screen();
    
    //Show the scope is in FEL mode
    display_set_fg_color(WHITE_COLOR);
    display_text(340, 230, "FEL mode active");
        
    //Set the address to run the FEL code
    address = 0xFFFF0020;
  }
  //****************************************************************************
  
  //Start the chosen code
  __asm__ __volatile__ ("mov pc, %0\n" :"=r"(address):"0"(address));
}

//------------------------------------------------------------------------------

int32 load_from_SDcard(uint32 address)
{   
  unsigned int blocks;
  int retval;
  
    //Display the text with orange color
    display_set_fg_color(ORANGE_COLOR);
    display_text(360, 250, "LOADING...");
    
    //Wait until the 500 milliseconds have passed
    delay_ms(500); 
  
    //Load the first program sector from the SD card
    if(sd_card_read(address, 1, buffer) != SD_OK)// odstraneny vykricnik pre test !=
    {
      display_set_fg_color(RED_COLOR);
      display_text(295, 300, "SD card program read failed");
      
      delay_ms(2000); 
      return 1;     //run FEL mode
    }

    //Check if there is a brom header there
    if(memcmp(&buffer[4], "eGON.EXE", 8) != 0)//!
    {

      if (address != UPDATE_PROGRAM_START_SECTOR)
      {
        display_set_fg_color(RED_COLOR);
        display_text(335, 270, "Not an executable");

        display_set_fg_color(BLUE_COLOR);
        display_text(270, 290, "Main FW missing, trying Updater...");
        
        //Set the address to run the loaded updater program
        return load_from_SDcard(UPDATE_PROGRAM_START_SECTOR);
      }
      
      display_set_fg_color(RED_COLOR);
      display_text(335, 310, "Not an executable");
      
      display_set_fg_color(WHITE_COLOR);
      //display_text(335, 300, "Not an executable");
      display_text(280, 330, "No valid FW found -> FEL mode");
      
      delay_ms(3000); 
      return 1;     //run FEL mode
    }

    //Get the length from the header
    length = ((buffer[19] << 24) | (buffer[18] << 16) | (buffer[17] << 8) | buffer[16]);

    //Calculate the number of sectors to read
    blocks = (length + 511) / 512;

    //Copy the first program bytes to DRAM (So the eGON header is skipped)
    memcpy((void *)0x80000000, &buffer[32], 480);

    //Check if more data needs to be read
    if(blocks > 1)
    {
      //Already read the first block
      blocks--;

      //Load the remainder of the program from the SD card
      if((retval = sd_card_read(address + 1, blocks, (void *)0x800001E0)) != SD_OK) 
      {
        //Clear the screen
        clear_screen();
          
        display_set_fg_color(RED_COLOR);
        display_text(190, 100, "SD card: Failed reading program sector");
        display_text(190, 130, "Error:");
        display_text(190, 160, "Sector:");

        display_set_fg_color(WHITE_COLOR);
        display_decimal(260, 130, retval);
        display_decimal(260, 160, blocks);

        display_set_fg_color(ORANGE_COLOR);
        display_text(190, 210, "Entering FEL mode...");

        delay_ms(3000); 
        return 1;     //run FEL mode
      }
    }
    return 0;
}

//------------------------------------------------------------------------------

void displey_time(void)
{  
  if(waittime == 10) havetouch = 1; 
  
  #ifndef DEBUG
  waittime--;  
  #endif
    
  if (time != waittime/3200) 
  {   
    time = waittime/3200;
    display_set_fg_color(BLACK_COLOR);
    //Fill the settings background
    display_fill_rect(490, 150, 10, 13);  //x , y , sirka, vyska
    
    display_set_fg_color(WHITE_COLOR);
    display_decimal(490, 150, time);
  }
}

//------------------------------------------------------------------------------

void delay_ms(uint32 ms)
{    
  volatile uint32 i, j;

  for(j = 0; j < ms; j++)
  {
    // At 600MHz CPU_CLK 5000 = ~1ms
    for(i = 0; i < 5000; i++);
  }
}

//******************************************************************************