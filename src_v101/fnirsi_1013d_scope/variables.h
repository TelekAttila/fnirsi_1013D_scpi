//----------------------------------------------------------------------------------------------------------------------------------

#ifndef VARIABLES_H
#define VARIABLES_H

//----------------------------------------------------------------------------------------------------------------------------------

#include <string.h>

#include "types.h"
#include "font_structs.h"
#include "fnirsi_1013d_scope.h"
#include "ff.h"

//----------------------------------------------------------------------------------------------------------------------------------
//Version info
//----------------------------------------------------------------------------------------------------------------------------------

#define VERSION_STRING             "v1.01m5" // Settings and Diagnostics switch button first in the tab bars

//Marks this fork: the upstream firmware plus the USB remote control (SCPI and '#' commands). The number
//is the version of that remote control interface; raise it when commands change. It is shown
//under the version on the screen and after it in the SCPI *IDN? reply. Kept apart from
//VERSION_STRING because that one is also written into saved files and read by the updater.
#define VERSION_SUFFIX             "SCPI2"
#define VERSION_STRING_FULL        VERSION_STRING " " VERSION_SUFFIX

#define VERSION_STRING_XPOS             698  //690//681
#define VERSION_STRING_YPOS              21
#define VERSION_SUFFIX_YPOS              32    //Second line, under the version

//----------------------------------------------------------------------------------------------------------------------------------
//Defines
//----------------------------------------------------------------------------------------------------------------------------------

#define VIEW_NOT_ACTIVE                   0
#define VIEW_ACTIVE                       1

#define VIEW_ITEM_XSTART                  2
#define VIEW_ITEM_YSTART                  0
#define VIEW_ITEM_WIDTH                 182
#define VIEW_ITEM_HEIGHT                120

#define VIEW_ITEM_TRACE_POINTS          182//180

//v1.00v8: trace points of a channel: Peak and Pro keep a minimum and a maximum for every pixel
#define TRACE_POINTS_MAX               1464

#define VIEW_ITEM_XNEXT                 182
#define VIEW_ITEM_YNEXT                 120

#define VIEW_ITEM_XLAST                 720

#define VIEW_THUMBNAIL_DATA_SIZE     400000
#define VIEW_FILE_NUMBER_DATA_SIZE     2000

#define VIEW_MAX_ITEMS                 1000

#define VIEW_ITEMS_PER_PAGE              16

#define VIEW_TYPE_MASK                    7//3   v1.00v3: five types

#define VIEW_TYPE_PICTURE                 0
#define VIEW_TYPE_WAVEFORM                1
#define VIEW_TYPE_REF                     2
#define VIEW_TYPE_BODE                    3     //v1.00v3: saved frequency responses (\bode\)
#define VIEW_TYPE_SPECTRUM                4     //v1.00v3: saved spectra (\spectrum\)
#define VIEW_TYPE_BODE_PICTURE            5     //v1.00v5: screen pictures of the frequency response view (\pic_bode\)
#define VIEW_TYPE_SPECTRUM_PICTURE        6     //v1.00v5: screen pictures of the spectrum view (\pic_spec\)

//v1.00v5: the three picture types (bitmaps of the screen)
#define VIEW_TYPE_IS_PICTURE(t)           (((t) == VIEW_TYPE_PICTURE) || ((t) == VIEW_TYPE_BODE_PICTURE) || ((t) == VIEW_TYPE_SPECTRUM_PICTURE))

//v1.00v3: CSV export next to the saved files, each switched on its own (Settings > Files & USB)
#define CSV_EXPORT_SCOPE                  0x01
#define CSV_EXPORT_BODE                   0x02
#define CSV_EXPORT_SPECTRUM               0x04
#define CSV_EXPORT_DECODER                0x08     //v1.01c4: Save of the decoder List writes a .csv too

#define VIEW_MAX_TYPES                    7//3   v1.00v3: + frequency response, spectrum; v1.00v5: + their pictures

#define VIEW_ITEM_SELECTED_XSTART        77
#define VIEW_ITEM_SELECTED_YSTART        45

//States for displaying the selected signs
#define VIEW_ITEM_NOT_SELECTED            0
#define VIEW_ITEM_SELECTED_NOT_DISPLAYED  1
#define VIEW_ITEM_SELECTED_DISPLAYED      2
#define VIEW_ITEM_NOT_SELECTED_DISPLAYED  3

//States for select mode
#define VIEW_SELECT_NONE                  0
#define VIEW_SELECT_ALL                   1
#define VIEW_SELECT_INDIVIDUAL            2

//States for bottom file menu displaying
#define VIEW_BOTTON_MENU_INIT             3     //This is a combination of init and show, so show needs to be 1
#define VIEW_BOTTON_MENU_SHOW             1     //Needs to be 1 / 0 for the show and hide since an exor is used to toggle the modes
#define VIEW_BOTTON_MENU_HIDE             0
#define VIEW_BOTTOM_MENU_ACTIVE           8     //A flag needed for the simulator to signal picture viewing is active, so it can give touch on quit

#define VIEW_TRACE_LOAD_OK                0
#define VIEW_TRACE_LOAD_ERROR             1

#define VIEW_BITMAP_LOAD_OK               0
#define VIEW_BITMAP_LOAD_ERROR            1

#define VIEW_CONFIRM_DELETE_NO            1
#define VIEW_CONFIRM_DELETE_YES           2

#define VIEW_NUMBER_OF_SETTINGS         240//200

#define INPUT_CALIBRATION_SECTOR        708    //Location of the input calibration data on the SD card
#define INPUT_CALIBRATION_SETTING_OFFSET  8    //256 all, used 14*32bit=28; (8-40byte)  //0 and 1 checksum
#define DC_SHIFT_SETTING_OFFSET          40    //256 all, used 6*32bit=12;  (40-52byte) //8-52byte calculate checksum
#define ACAL_WORD_OFFSET                 64    //v1.01d3: ADC core calibration block (16-bit words 64..151, own magic and checksum)

//v1.01l7: MMU with the D-cache (write-through) for the LA buffer and summaries, the photo buffers (p, Save screen) and the
//stacks; 0 = as before l7 (no MMU, the D-cache does not work). fnirsi_1013d_scope.c mmu_setup
//v1.01l8: the whole DRAM (code too: with the MMU on the I-cache follows the C bit of the section)
#define USE_MMU_DCACHE                    1

#define SETTINGS_SECTOR                 709    //old 700 Location of the settings on the SD card for now
#define DISPLAY_CONFIG_SECTOR           710

//Kind of build: 1 a development build that is loaded into RAM over FEL, 0 a release build that
//is installed on the SD card. Chosen on the make command line (build.sh does that):
//  make build EXTRA_CFLAGS=-DDEV_BUILD=0
#ifndef DEV_BUILD
#define DEV_BUILD                       1
#endif

//Development builds: 1 forces USB serial (CDC) mode on at every start, whatever the saved
//menu setting says, so a build loaded over FEL is always reachable from the PC. Such a
//build cannot act as USB mass storage.
#define DEV_FORCE_SERIAL_MODE           DEV_BUILD

//Development builds: 1 guards the start of a build that was loaded through the "#FEL" USB
//command. Such a start finds boot choice 2 (FEL) still on the SD card. The guard leaves it
//there and runs the hardware watchdog until the PC sends its first command, so a build
//that hangs while starting resets itself and comes back in FEL mode with nobody touching
//the scope. The first command received (or 30 seconds without one) ends the guard: the
//boot choice goes back to 4 (boot menu) and the watchdog is switched off.
//With 0 only a leftover FEL boot choice is put back to 4 at start; the watchdog is never used.
#define DEV_FEL_SESSION_GUARD           DEV_BUILD

//Development builds: 1 keeps settings on the SD card that this version cannot read (another firmware
//version wrote them) instead of replacing them with defaults at start. A build loaded over FEL runs
//beside the firmware installed on the card, and that one would lose its settings, also its USB serial
//mode, and could then not be reached from the PC any more. Switching the scope off with the power
//button still saves the settings of the running build.
#define DEV_KEEP_FOREIGN_SETTINGS       DEV_BUILD

//Test aid for the guard above: 1 makes the build hang on purpose right after the SD card
//is mounted. Must be 0 in any build that is meant to run.
#define DEV_TEST_HANG_AT_START          0
#define STARTUP_CONFIG_ADDRESS          ((volatile uint8 *)0x81BFFC1F) //0-PECO, 1-Update, 2-FEL, >3 menu
                                               //configuration_data         file_setup 
#define CHANNEL1_SETTING_OFFSET          8     //24 all, used 11*16bit=11   used 21*16bit
#define CHANNEL2_SETTING_OFFSET          32    //24 all, used 11*16bit      used 21*16bit 
#define TRIGGER_SETTING_OFFSET           56    //24 all, used  10*16bit     used 11*16bit
#define OTHER_SETTING_OFFSET             80    //40 all, used 28*16bit      used 10*16bit 
//v1.00z4: fixed places after the 28 words used above (older settings have 0 there)
#define OTHER_ROLLMEMORY_OFFSET          (OTHER_SETTING_OFFSET + 30)    //roll record length (0 = default)
#define OTHER_STARTLASTVIEW_OFFSET       (OTHER_SETTING_OFFSET + 31)    //Start in last view on / off
#define OTHER_LASTVIEW_OFFSET            (OTHER_SETTING_OFFSET + 32)    //view at power off
#define OTHER_REFROLL_OFFSET             (OTHER_SETTING_OFFSET + 33)    //v1.00z7: on states of the roll REF set (bit mask)

//v1.01f2: the DC offset of a channel kept while it is in AC coupling (back on DC it is set again), in mV at the
//input (probe 1x), words 164 / 165 of sector 709, word 166 = DC_SAVED_MAGIC when they are valid (free before)
#define DC_SAVED_CH1_OFFSET              164
#define DC_SAVED_CH2_OFFSET              165
#define DC_SAVED_VALID_OFFSET            166
#define DC_SAVED_MAGIC                   0xDC00   //bit 0 CH1 valid, bit 1 CH2 valid
#define OTHER_I2C_OFFSET                 (OTHER_SETTING_OFFSET + 34)    //v1.01a2: I2C decoder on / off (v1.01a3: bits, scope_i2c_settings_word)
#define OTHER_TRACEFLAGS_OFFSET          (OTHER_SETTING_OFFSET + 34)    //v1.01d5: word 114 (free since v1.01d0, 0): bit 0 = Auto without Sin x
#define TRACEFLAG_AUTO_NO_SINX           0x0001
#define TRACEFLAG_TRIG_INV_SCREEN        0x0002    //v1.01h9: bit 1 = trig_inv_screen (0 in older settings: the edge of the input)
#define TRACEFLAG_TRIG_KEEP_VOLTS        0x0004    //v1.01i1: bit 2 = trig_keep_volts
#define TRACEFLAG_SAVE_ASK_NAME          0x0008    //v1.01i1: bit 3 = save_ask_name (Ask for a name on SAVE)
#define TRACEFLAG_REF_SHOW_NAME          0x0010    //v1.01i1: bit 4 = ref_show_name (REF name instead of REFn)
#if 0 //v1.01i5: on by default, so the bit means the opposite (0 in older settings = bar only)
#define TRACEFLAG_HMOVE_BAR_ONLY         0x0020    //v1.01i4: bit 5 = hmove_bar_only (no left / right move by dragging the screen)
#endif
#define TRACEFLAG_HMOVE_DRAG             0x0020    //v1.01i5: bit 5 = dragging the screen moves left / right (hmove_bar_only 0)
#define OTHER_STARTFLAGS_OFFSET          244   //v1.01f6: start flags (word 244, 0 in older settings; from 240 not in wave files)
#define STARTFLAG_NO_PICTURE             0x0001   //bit 0 = no startup picture (scope.bmp)
#define OTHER_I2C_SDA_OFFSET             (OTHER_SETTING_OFFSET + 35)    //v1.01a3: manual SDA threshold in mV (0 = 1650)
#define OTHER_I2C_SCL_OFFSET             (OTHER_SETTING_OFFSET + 36)    //v1.01a3: manual SCL threshold in mV (0 = 1650)
#define OTHER_DEC_OFFSET                 (OTHER_SETTING_OFFSET + 37)    //v1.01b1: protocol, UART and SPI settings (scope_dec_settings_word)
#define OTHER_DEC_BAUD_OFFSET            (OTHER_SETTING_OFFSET + 38)    //v1.01b1: UART baud rate index (0 in older settings: taken as 9600)
#define OTHER_DEC_START_OFFSET           (OTHER_SETTING_OFFSET + 39)    //v1.01b2: decoder start settings and LIN baud (scope_dec_start_word)
#define LAST_VIEW_SCOPE                  0
#define LAST_VIEW_SPECTRUM               1
#define LAST_VIEW_BODE                   2
#define ROLL_MEMORY_DEFAULT              3000
#define CURSOR_SETTING_OFFSET            120   //16 all, used  7*16bit      used  7*16bit
#define MEASUREMENT_SETTING_OFFSET       136   //32 all, used 28*16bit      used 26*16bit
#define CALIBRATION_SETTING_OFFSET       168   //16 all, used 12*16bit   
#define CALIBRATION_SETTING_OFFSET_C     184   // 8 all, used  4*16bit 
#define FPGA_SETTING_OFFSET              192   //16 all, used 12*16bit 
#define BODE_SETTING_OFFSET              208   //v1.00v2: 8 all, used 7*16bit (frequency response settings)
#define SPECTRUM_SETTING_OFFSET          216   //v1.00v4: 16 all, used 10*16bit (spectrum analyser settings)
#define DEC_CHIPNAME_OFFSET             232   //v1.01b4: 14 words, the NAME of the decoder's chosen chip (2 characters per word)
//#define DEC_CHIPNAME_WORDS               14
#define DEC_CHIPNAME_WORDS               4     //v1.01c3: 232..235 the SHORT name of the chosen I2C chip (7 characters + 0)
#define DEC_FREE_OFFSET                 236   //v1.01c3: 236..244 free (written as 0; older settings may have the rest of the NAME there)
#define DEC_FREE_WORDS                   9
//v1.01c6: settings without bit 1 of word 245 (DEC_FLAGS_CLEAN) are cleared in 236..244 when loaded (the rest of the old
//I2C chip NAME); every save writes the bit and zeros there. From v1.01c6 on 236..244 (9 words) and 255 are free for use.
#define DEC_FLAGS_CLEAN                 0x0002
//v1.01c8: the CAN decoder in the free words: 236..239 the SHORT name of the chosen \chips\can file, 240 the CAN settings
//(scope_can_settings_word: rate, RX/TX or CAN_H, trigger), 241 / 242 the trigger ID (low 16 bits; high 13 bits and bit 15
//extended). Free now: 243, 244 and 255
#define DEC_CANNAME_OFFSET              236
#define DEC_CAN_OFFSET                  240
#define DEC_CANTRIG_OFFSET              241
//#define DEC_FREE2_OFFSET                243
//#define DEC_FREE2_WORDS                  2
//v1.01c9: 243 the CAN FD data rate and DMX Inv (scope_dec_ext_word); free now: 244 and 255
#define DEC_EXT_OFFSET                  243
#define DEC_FREE2_OFFSET                244
#define DEC_FREE2_WORDS                  1
#define DEC_FLAGS_OFFSET                245   //v1.01c3: decoder flags (scope_dec_flags_word); 0 in all older settings
                                              //         (character 27 of the old NAME, always 0): bit 0 labels in HEX without 0x
#define DEC_TRIG_OFFSET                 246   //v1.01b8: the decoder trigger (scope_dec_trig_word)
#define DEC_XCNAME_OFFSET               247   //v1.01c2: 8 words, the SHORT names of the chosen 1-Wire / SPI chips (255 the last free word)
//v1.01d0: ALL decoder settings are in their own SD sector 711 (map: decoder.h, DECODER_SETTINGS_SECTOR). In this sector
//709 the old decoder words 114..119 (OTHER_I2C .. OTHER_DEC_START) and 232..254 (DEC_CHIPNAME .. DEC_XCNAME) are no
//longer read; every save writes them as 0, so they are free (the DEC_FLAGS_CLEAN marker of word 245 is not needed for
//them any more). Free words of sector 709 now: 4..7, 19..31, 43..55, 66..79, 108, 109, 114..119, 164..167, 180..183,
//188..191, 207, 226..231, 232..255 (all 0 after the first save of v1.01d0 for 114..119 / 232..254; the others may still
//hold data of old versions). The CSV switch of the decoder List stays in csvexport (cursor words).
//v1.01d5: word 114 = trace flags (OTHER_TRACEFLAGS_OFFSET), so 115..119 are the free ones of that group.
//v1.01f2: words 164..166 = the DC offsets kept during AC coupling (DC_SAVED_*), so 167 is the free one of that group.
//v1.01k1: word 167 = USB photo format (USB_PHOTO_OFFSET), free in that group now: none.
//v1.01m0: word 207 = FPGA bus CLK (0xB500 | level, FPGA_BUS_CLK_MAGIC in fpga_control.h), no longer free.
#define USB_PHOTO_OFFSET                 167
#define USB_PHOTO_MAGIC                  0xB000   //low 2 bits: 0 BMP, 1 PNG, 2 BMP + PNG (no magic in older settings: BMP)
                                       //246 next  (VIEW_NUMBER_OF_SETTINGS 240: the words from 240 are not in wave files)
                                                
#define SETTING_SECTOR_VERSION_HIGH  0x0100    // 0x0100    //load default settings
#define SETTING_SECTOR_VERSION_LOW   0x0015    //>0x0002    //nova verzia ma ma 2 na 709 sector

#define WAVEFORM_FILE_VERSION    0x01000002    //Version 1.0.0.2

//v1.01k0: the record length of a saved waveform in the setup block of the .wav file (viewfilesetupdata, 32 bit words;
//words 4..7 were always 0 there, the firmware string ends in word 3). Not sector 709: its words 4..7 are not touched.
//The file version stays 0x01000002 (older firmware reads the file as before; the words are in the checksum 1..239)
#define WAV_SAMPLES_MAGIC_OFFSET         4
#define WAV_SAMPLES_COUNT_OFFSET         5     //samples per channel in the file (fpgasettings.totalsamples at save)
#define WAV_SAMPLES_TRIG_OFFSET          6     //fpgasettings.settriggerpoint at save
#define WAV_SAMPLES_MAGIC                0x534E4B30    //"0KNS" (k0, number of samples)
//v1.01k1: the same words in the header of a .ref file (CHANNELSETTINGS from word 8): record length and trigger index
#define REF_SAMPLES_MAGIC_OFFSET         4
#define REF_SAMPLES_COUNT_OFFSET         5
#define REF_SAMPLES_TRIG_OFFSET          6
#define REF_SAMPLES_MAGIC                0x524E4B31    //"1KNR" (k1, REF number of samples)

#define WAVEFORM_FILE_ERROR             200

#define THUMBNAIL_POINTER_RIGHT           0
#define THUMBNAIL_POINTER_LEFT            1
#define THUMBNAIL_POINTER_DOWN            2

#define PICTURE_HEADER_SIZE               70
#define PICTURE_DATA_SIZE                 (800 * 480 * 2)                              //trace data
#define PICTURE_FILE_SIZE                 (PICTURE_HEADER_SIZE + PICTURE_DATA_SIZE)    //Bitmap header + pixel data

#define PICTURE_HEADER_MISMATCH           100

#define MESSAGE_SAVE_SUCCESSFUL           0
#define MESSAGE_FILE_CREATE_FAILED        1
#define MESSAGE_FILE_OPEN_FAILED          2
#define MESSAGE_FILE_WRITE_FAILED         3
#define MESSAGE_FILE_READ_FAILED          4
#define MESSAGE_FILE_SEEK_FAILED          5
#define MESSAGE_FILE_DELETE_FAILED        6

#define MESSAGE_DIRECTORY_CREATE_FAILED   7

#define MESSAGE_FILE_SYSTEM_FAILED        8

#define MESSAGE_THUMBNAIL_FILE_CORRUPT    9
#define MESSAGE_THUMBNAIL_FILE_FULL      10

#define MESSAGE_BMP_HEADER_MISMATCH      11

#define MESSAGE_WAV_VERSION_MISMATCH     12
#define MESSAGE_ERROR_VERSION_MISMATCH   13

#define MESSAGE_WAV_CHECKSUM_ERROR       14//13

#define MESSAGE_REF_BUFF_EMPTY_ERROR     15//14

//----------------------------------------------------------------------------------------------------------------------------------
//Number of bits used for fixed point calculations on the voltages

#define VOLTAGE_SHIFTER                21

//----------------------------------------------------------------------------------------------------------------------------------
//Menu positions and dimensions
//----------------------------------------------------------------------------------------------------------------------------------
//Keyboard button and menu

#define KEY_BUTTON_XPOS                     400//150

#define KEY_BUTTON_YPOS                       5
#define KEY_BUTTON_WIDTH                     30
#define KEY_BUTTON_HEIGHT                    35

#define KEY_BUTTON_BG_WIDTH                  40 //103
#define KEY_BUTTON_BG_HEIGHT                 35

#define KEY_MENU_XPOS                         210//0 // KEY_BUTTON_XPOS 400

#define KEY_MENU_YPOS                        48//50//
#define KEY_MENU_WIDTH                      297// sirka
#define KEY_MENU_HEIGHT                     394//

#define KEY_TOUCHED_COLOR            0x000000FF

//----------------------------------------------------------------------------------------------------------------------------------
//MENU button 

#define MENU_BUTTON_XPOS        0
#define MENU_BUTTON_YPOS        3
#define MENU_BUTTON_WIDTH      70
#define MENU_BUTTON_HEIGHT     38

//----------------------------------------------------------------------------------------------------------------------------------
//Main menu (2, 46, 147, 416)
//v1.00q5: eight rows of 52 px as in the MCP firmware (was five rows of 59 px, height 292)

#define MAIN_MENU_XPOS            2
#define MAIN_MENU_YPOS           46
#define MAIN_MENU_WIDTH         147
//#define MAIN_MENU_HEIGHT        292
#if 0 //v1.01i9: nine rows (LA) of 46 px
#define MAIN_MENU_HEIGHT        416     //MM_ROWS * MM_PITCH
#endif
#if 0 //v1.01j0: down to the bottom of the screen (9 * 48, y 46 .. 478)
#define MAIN_MENU_HEIGHT        414     //MM_ROWS * MM_PITCH (v1.01i9: 9 * 46)
#endif
#define MAIN_MENU_HEIGHT        432     //MM_ROWS * MM_PITCH (v1.01j0: 9 * 48)

//Main menu rows, top to bottom: modes first, then the tools, USB (takes the scope off-line) last
#if 0 //v1.01i9: Logic analyzer (LA) under Frequency response, nine rows of 46 px
#define MM_ROW_SCOPE              0
#define MM_ROW_SPECTRUM           1
#define MM_ROW_BODE               2
#define MM_ROW_PICTURES           3
#define MM_ROW_WAVEFORMS          4
#define MM_ROW_SETTINGS           5
#define MM_ROW_DIAGNOSTICS        6
#define MM_ROW_USB                7
#define MM_ROWS                   8

#define MM_PITCH                 52     //Height of one row (hit area), separator on its last line
#define MM_BTN_X                  9     //Button inside the row
#define MM_BTN_DY                 9
#endif
#define MM_ROW_SCOPE              0
#define MM_ROW_SPECTRUM           1
#define MM_ROW_BODE               2
#define MM_ROW_LA                 3     //v1.01i9: logic analyzer page (logic_analyzer.c)
#define MM_ROW_PICTURES           4
#define MM_ROW_WAVEFORMS          5
#define MM_ROW_SETTINGS           6
#define MM_ROW_DIAGNOSTICS        7
#define MM_ROW_USB                8
#define MM_ROWS                   9

#if 0 //v1.01j0: 48 px rows, 38 px buttons
#define MM_PITCH                 46     //Height of one row (hit area), separator on its last line (v1.01i9: 46, was 52)
#endif
#define MM_PITCH                 48     //Height of one row (hit area), separator on its last line (v1.01j0: 48)
#define MM_BTN_X                  9     //Button inside the row
#define MM_BTN_DY                 5     //v1.01i9: 5, was 9
#define MM_BTN_W                131
#if 0 //v1.01j0
#define MM_BTN_H                 35
#endif
#define MM_BTN_H                 38     //v1.01j0: 38, was 35

//Rows that are not implemented yet are drawn grey and do nothing when touched
//#define MM_SPECTRUM_AVAILABLE     0
#define MM_SPECTRUM_AVAILABLE     1     //v1.00q6
#define MM_BODE_AVAILABLE         1     //v1.00t1

//Menu system settings
#define SYSTEM_MENU_XPOS                     150
#define SYSTEM_MENU_YPOS          MAIN_MENU_YPOS//46
#define SYSTEM_MENU_WIDTH                    244
//#define SYSTEM_MENU_HEIGHT                   413
#define SYSTEM_MENU_HEIGHT                   295     //v1.00s4: five rows of 59 px

//Screen brightness settings
#define S_BRIGHTNESS_MENU_XPOS               395// nema byt 396 tj 2pixely medzera ?
#define S_BRIGHTNESS_MENU_YPOS    MAIN_MENU_YPOS//46
#define S_BRIGHTNESS_MENU_WIDTH              331
//#define S_BRIGHTNESS_MENU_HEIGHT              58
#define S_BRIGHTNESS_MENU_HEIGHT             116     //v1.00s5: the Display panel, two rows of 58 px (the switch moved)

//Grid brightness settings
#define G_BRIGHTNESS_MENU_XPOS               395
#define G_BRIGHTNESS_MENU_YPOS               104//46
#define G_BRIGHTNESS_MENU_WIDTH              331
#define G_BRIGHTNESS_MENU_HEIGHT              58

//Other settings    59step
#define OTHER_MENU_XPOS                      395
#define OTHER_MENU_YPOS                      46//163//46
#define OTHER_MENU_WIDTH                     210
//#define OTHER_MENU_HEIGHT                    413//296
#define OTHER_MENU_HEIGHT                    430     //v1.00s4: four groups with headings

//Calibration menu
#define CALIBRATION_MENU_XPOS                395
#define CALIBRATION_MENU_YPOS                222//46
#define CALIBRATION_MENU_WIDTH               199
#define CALIBRATION_MENU_HEIGHT               59

//RTC settings menu
#define RTC_MENU_XPOS               395
#define RTC_MENU_YPOS               106//46
#define RTC_MENU_WIDTH              200
#define RTC_MENU_HEIGHT             353
//----------------------------------------------------------------------------------------------------------------------------------
//Max light button

#define MAXLIGHT_BUTTON_XPOS                75
#define MAXLIGHT_BUTTON_YPOS                 3
#define MAXLIGHT_BUTTON_WIDTH               43//24//sirka
#define MAXLIGHT_BUTTON_HEIGHT              38

//----------------------------------------------------------------------------------------------------------------------------------
//Time text 12:00:00 (647, 5, 50, 13)

#define TIME_TEXT_XPOS                     123
#define TIME_TEXT_YPOS                       3
#define TIME_TEXT_WIDTH                     48
#define TIME_TEXT_HEIGHT                    13

//----------------------------------------------------------------------------------------------------------------------------------
//Run and stop text

#define RUN_STOP_TEXT_XPOS                 127
#define RUN_STOP_TEXT_YPOS                  22
#define RUN_STOP_TEXT_WIDTH                 38
#define RUN_STOP_TEXT_HEIGHT                18

//----------------------------------------------------------------------------------------------------------------------------------
//Channel button and menu

#define CH1_BUTTON_XPOS                    174
#define CH2_BUTTON_XPOS                    281

#define CH_BUTTON_YPOS                       5
#define CH_BUTTON_WIDTH                     30
#define CH_BUTTON_HEIGHT                    35

#define CH_BUTTON_BG_WIDTH                 103
#define CH_BUTTON_BG_HEIGHT                 35

#define CH1_MENU_XPOS      3//CH1_BUTTON_XPOS-157
#define CH2_MENU_XPOS      3//CH2_BUTTON_XPOS-157

#define CH_MENU_YPOS                        48//46
#define CH_MENU_WIDTH                      418//416//334+82
#define CH_MENU_HEIGHT                     338

#define CH1_TOUCHED_COLOR            0x000000FF
#define CH2_TOUCHED_COLOR            0x00FF0000

//----------------------------------------------------------------------------------------------------------------------------------
//Channel REF menu

#define CH_REF_MENU_XPOS        CH_MENU_WIDTH + 2

#define CH_REF_MENU_YPOS         48//46
#define CH_REF_MENU_WIDTH       277//268//140//100//
#define CH_REF_MENU_HEIGHT      236//338

//----------------------------------------------------------------------------------------------------------------------------------
//Channel MATH menu

#define CH_MATH_MENU_XPOS        CH_MENU_WIDTH + 2

#define CH_MATH_MENU_YPOS        92//46
#define CH_MATH_MENU_WIDTH      171//172//140//72//100//
#define CH_MATH_MENU_HEIGHT     236//338

//----------------------------------------------------------------------------------------------------------------------------------
//channel voltage per division buttons

#if 0     //v1.01f3: all CTRL menu buttons 46 px high and 63 px wide (x 734..796)
#define CH1_VOLT_DIV_MENU_YPOS             156     //v1.01b3: was 99, the decoder buttons above it (v1.01b5: 156, was 152)
#if 0     //v1.01f2: 294 with the 46 high buttons
#define CH2_VOLT_DIV_MENU_YPOS             294     //v1.01b3: was 264 (v1.01b5: 294, was 292)
#endif
#define CH2_VOLT_DIV_MENU_YPOS             292     //v1.01f2: the buttons 50 high, gaps List 7 / CH1-CH2 8 / 50 % 7

//v1.01f2: the V+ / V- (Offset + / -) buttons and the channel strip between them, relative to the *_VOLT_DIV_MENU_YPOS
#define VDIV_BTN_H                          50     //button height (was 46)
#define VDIV_STRIP_OFS                      54     //channel strip (was 50)
#define VDIV_STRIP_H                        20
#define VDIV_MINUS_OFS                      78     //V- button (was 74)
#define VDIV_TEXT_OFS                       18     //text of V+ / V- (was 16)

//v1.01f2: the touch ranges (ytouch) of the buttons of a channel whose buttons start at y0, the borders in the middle of
//the gaps: V+ y0 - 4 .. y0 + 51, strip y0 + 52 .. y0 + 75, V- y0 + 76 .. y0 + 130; the 50 % button from 423
#define VDIV_HIT_PLUS(y0)     ((ytouch >= ((y0) - 4)) && (ytouch <= ((y0) + VDIV_BTN_H + 1)))
#define VDIV_HIT_STRIP(y0)    ((ytouch >= ((y0) + VDIV_BTN_H + 2)) && (ytouch <= ((y0) + VDIV_MINUS_OFS - 3)))
#define VDIV_HIT_MINUS(y0)    ((ytouch >= ((y0) + VDIV_MINUS_OFS - 2)) && (ytouch <= ((y0) + VDIV_MINUS_OFS + VDIV_BTN_H + 2)))
#define VDIV_50_TOP           (CH2_VOLT_DIV_MENU_YPOS + VDIV_MINUS_OFS + VDIV_BTN_H + 3)
#endif

//v1.01f3: the CTRL menu column (rightmenustate 1): CTRL 5..50, Decode 60..105, List 115..160, CH1 V+ 170..215, strip
//220..239, V- 244..289, CH2 V+ 299..344, strip 349..368, V- 373..418, 50 % TRIG / Show grid 427..472 (all buttons 46 high)
#define RBTN_X                             734     //x of the CTRL menu buttons (was 739)
#define RBTN_W                              63     //width (was 51)
#define RBTN_H                              46     //height of all CTRL menu buttons (as 50 % TRIG)
#define RBTN_GAP                             9     //gap between the button groups
#define CTRL_BTN_Y                           5
#define TRIG50_Y                           427

#if 0 //v1.01f4: the channel strip 24 high, the gaps between the groups 7 (were 9)
#define CH1_VOLT_DIV_MENU_YPOS             170
#define CH2_VOLT_DIV_MENU_YPOS             299
#endif
//v1.01f4: CTRL 5..50, Decode 58..103, List 111..156, CH1 V+ 164..209, strip 214..237, V- 242..287, CH2 V+ 295..340,
//strip 345..368, V- 373..418, 50 % TRIG 427..472
#define CH1_VOLT_DIV_MENU_YPOS             164
#define CH2_VOLT_DIV_MENU_YPOS             295

//the V+ / V- (Offset + / -) buttons and the channel strip between them, relative to the *_VOLT_DIV_MENU_YPOS
#define VDIV_BTN_H                      RBTN_H     //button height 46
#define VDIV_STRIP_OFS                      50     //channel strip (46 + 4)
#if 0 //v1.01f4: the strip 24 high
#define VDIV_STRIP_H                        20
#define VDIV_MINUS_OFS                      74     //V- button (50 + 20 + 4)
#endif
#define VDIV_STRIP_H                        24     //v1.01f4: was 20
#define VDIV_MINUS_OFS                      78     //v1.01f4: V- button (50 + 24 + 4)
#define VDIV_TEXT_OFS                       16     //text of V+ / V-

//v1.01f3: the touch ranges (ytouch), the borders in the middle of the gaps:
//CH1 165..217 / 218..241 / 242..293, CH2 294..346 / 347..370 / 371..422, 50 % from 423
#if 0 //v1.01f4: 7 px gaps above V+ (were 9)
#define VDIV_HIT_PLUS(y0)     ((ytouch >= ((y0) - 5)) && (ytouch <= ((y0) + VDIV_BTN_H + 1)))
#endif
//v1.01f4: CH1 161..211 / 212..239 / 240..291, CH2 292..342 / 343..370 / 371..422, 50 % from 423
#define VDIV_HIT_PLUS(y0)     ((ytouch >= ((y0) - 3)) && (ytouch <= ((y0) + VDIV_BTN_H + 1)))
#define VDIV_HIT_STRIP(y0)    ((ytouch >= ((y0) + VDIV_BTN_H + 2)) && (ytouch <= ((y0) + VDIV_MINUS_OFS - 3)))
#define VDIV_HIT_MINUS(y0)    ((ytouch >= ((y0) + VDIV_MINUS_OFS - 2)) && (ytouch <= ((y0) + VDIV_MINUS_OFS + VDIV_BTN_H + 3)))
#define VDIV_50_TOP           (CH2_VOLT_DIV_MENU_YPOS + VDIV_MINUS_OFS + VDIV_BTN_H + 4)   //423
#define CTRL_HIT_BOTTOM       (CTRL_BTN_Y + RBTN_H + 3)                                    //54
#define RDEC_HIT_TOP          (CTRL_HIT_BOTTOM + 1)                                        //55
#if 0 //v1.01f4: 7 px gaps
#define RDEC_HIT_SPLIT        (RIGHT_DEC_BUTTON2_Y - 5)                                    //110
#define RDEC_HIT_BOTTOM       (CH1_VOLT_DIV_MENU_YPOS - 6)                                 //164
#endif
#define RDEC_HIT_SPLIT        (RIGHT_DEC_BUTTON2_Y - 4)                                    //v1.01f4: 107
#define RDEC_HIT_BOTTOM       (CH1_VOLT_DIV_MENU_YPOS - 4)                                 //v1.01f4: 160

//----------------------------------------------------------------------------------------------------------------------------------
// Acquisition button and menu

#define ACQ_BUTTON_XPOS                    388
#define ACQ_BUTTON_YPOS                      5
#define ACQ_BUTTON_WIDTH                    30
#define ACQ_BUTTON_HEIGHT                   35

#define ACQ_BUTTON_BG_WIDTH                103
#define ACQ_BUTTON_BG_HEIGHT                35

//#define ACQ_MENU_XPOS                      250//ACQ_BUTTON_XPOS
#define ACQ_MENU_XPOS                      198        //v1.00x2: left by 52 for the 4th column (right edge 730 as before)
#define ACQ_MENU_YPOS                       48//46
//#define ACQ_MENU_WIDTH                     456//380   v1.00v8: + a column for more trace modes
#define ACQ_MENU_WIDTH                     532        //v1.00x2: + 4th column (Persist above, Line below)
#define ACQ_MENU_COL3_X                    380        //v1.00v8: x of the new column in the menu (v1.00x2: Average above, More trace modes below)
#define ACQ_MENU_COL4_X                    456        //v1.00x2: x of the 4th column (Persist above, Line below)
#define ACQ_MENU_COL_W                     76         //v1.00x2: width of the columns right of the sample rate / time per div part
#define ACQ_MENU_MORE_LINE_Y               176        //v1.00w5: y of the Line width buttons in the More column (v1.00x2: not used)
#define ACQ_MENU_HEIGHT                    386

//----------------------------------------------------------------------------------------------------------------------------------
//Move fast button

#define MOVE_FAST_BUTTON_XPOS       496
#define MOVE_FAST_BUTTON_YPOS         5
#define MOVE_FAST_BUTTON_WIDTH       44
#define MOVE_FAST_BUTTON_HEIGHT      35

//next button 545

//----------------------------------------------------------------------------------------------------------------------------------
// Trigger button and menu

#define TRIGGER_BUTTON_XPOS                    546//560
#define TRIGGER_BUTTON_YPOS                      5
#define TRIGGER_BUTTON_WIDTH                    31
#define TRIGGER_BUTTON_HEIGHT                   35

#define TRIGGER_BUTTON_BG_WIDTH                 80
#define TRIGGER_BUTTON_BG_HEIGHT                35

#define TRIGGER_MENU_XPOS      TRIGGER_BUTTON_XPOS-38//28
#define TRIGGER_MENU_YPOS                       48//46
#define TRIGGER_MENU_WIDTH                     220//210//166
#define TRIGGER_MENU_HEIGHT                    336//280//280//246//336

//----------------------------------------------------------------------------------------------------------------------------------
// Signal generator button and menu

#define GEN_BUTTON_XPOS                    630//560
#define GEN_BUTTON_YPOS                      5
#define GEN_BUTTON_WIDTH                    28
#define GEN_BUTTON_HEIGHT                   35

#define GEN_BUTTON_BG_WIDTH                 62//80
#define GEN_BUTTON_BG_HEIGHT                35

#define GEN_MENU_XPOS                      508//GEN_BUTTON_XPOS-100//28
#define GEN_MENU_YPOS                       48//46
#define GEN_MENU_WIDTH                     220//210//166
#define GEN_MENU_HEIGHT                    393//392//280//280//246//336

//----------------------------------------------------------------------------------------------------------------------------------
// Battery button and menu

#define BATTERY_BUTTON_XPOS                    546//560
#define BATTERY_BUTTON_YPOS                      5
#define BATTERY_BUTTON_WIDTH                    31
#define BATTERY_BUTTON_HEIGHT                   35

#define BATTERY_BUTTON_BG_WIDTH                 80
#define BATTERY_BUTTON_BG_HEIGHT                35

#define BATTERY_MENU_XPOS      BATTERY_BUTTON_XPOS-38//28
#define BATTERY_MENU_YPOS                       46
#define BATTERY_MENU_WIDTH                     220//210//166
#define BATTERY_MENU_HEIGHT                    280//280//246//336

//----------------------------------------------------------------------------------------------------------------------------------
//Working window 2  (confirm progress etc....) 

#define WIN2_XPOS        300//280
#define WIN2_YPOS        177//185
#define WIN2_WIDTH       200//268//140//100//
#define WIN2_HEIGHT      70//135//125//110//338

//----------------------------------------------------------------------------------------------------------------------------------
// Sampling system

#define MAX_SAMPLE_BUFFER_SIZE            16382//3000//4095
//#define UINT32_SAMPLE_BUFFER_SIZE         (MAX_SAMPLE_BUFFER_SIZE / 4)
//v1.01d6: rounded up (4096 words = 16384 bytes, was 4095 = 16380): the wave file reads / writes SAMPLE_COUNT (16382)
//bytes per channel, the average and the math go through MAX_SAMPLE_BUFFER_SIZE bytes; they went 2 bytes past the
//buffers. The file format stays (33724 bytes)
#define UINT32_SAMPLE_BUFFER_SIZE         ((MAX_SAMPLE_BUFFER_SIZE + 3) / 4)

#define SAMPLE_COUNT                      MAX_SAMPLE_BUFFER_SIZE //samplecount  10000
#define SAMPLES_PER_ADC                   (SAMPLE_COUNT / 2)        //nofsamples 5000

//----------------------------------------------------------------------------------------------------------------------------------
//Typedefs
//----------------------------------------------------------------------------------------------------------------------------------

typedef struct tagTouchCoords           TOUCHCOORDS,          *PTOUCHCOORDS;

typedef struct tagDisplayPoints         DISPLAYPOINTS,        *PDISPLAYPOINTS;

typedef struct tagChannelSettings       CHANNELSETTINGS,      *PCHANNELSETTINGS;
typedef struct tagScopeSettings         SCOPESETTINGS,        *PSCOPESETTINGS;

typedef struct tagFPGASettings          FPGASETTINGS,         *PFPGASETTINGS;

typedef struct tagThumbnailData         THUMBNAILDATA,        *PTHUMBNAILDATA;

typedef struct tagPathInfo              PATHINFO,             *PPATHINFO;

typedef struct tagScreenTimeCalcData    SCREENTIMECALCDATA,   *PSCREENTIMECALCDATA;
typedef struct tagVoltCalcData          VOLTCALCDATA,         *PVOLTCALCDATA;
typedef struct tagFreqCalcData          FREQCALCDATA,         *PFREQCALCDATA;
typedef struct tagTimeCalcData          TIMECALCDATA,         *PTIMECALCDATA;

//----------------------------------------------------------------------------------------------------------------------------------

typedef void (*MEASUREMENTFUNCTION)(PCHANNELSETTINGS settings);

//----------------------------------------------------------------------------------------------------------------------------------
//Structures
//----------------------------------------------------------------------------------------------------------------------------------

struct tagTouchCoords
{
  uint16 x1;
  uint16 x2;
  uint16 y1;
  uint16 y2;
};

//----------------------------------------------------------------------------------------------------------------------------------

struct tagDisplayPoints
{
  uint16 x;
  uint16 y;  
};

//----------------------------------------------------------------------------------------------------------------------------------

struct tagChannelSettings
{
  //Settings
  uint8  enable;
  uint8  coupling;
  uint8  magnification;
  uint8  V_A;
  uint8  displayvoltperdiv;
  uint8  samplevoltperdiv;
  uint8  fftenable;
  uint8  invert;
  
  //Trace on screen position
  uint16 traceposition;
  uint16 triggerverticalposition;  //Screen position of the trigger level indicator

  //New setting for controlling the ground level of the ADC differential input
  //uint16 dcoffset;
  uint8  ADoverload;
  int16  dcoffset;
  
  //Inter ADC difference compensation
  int16  compensation;
  int16  adc1compensation;
  int16  adc2compensation;
  
  //DC offset calibration for center level of the ADC's
  uint16 dc_calibration_offset[7];
  
  //Input divider calibration values
  int32 input_calibration[7];
  
  //DC shift calibration value
  uint32 dc_shift_center;    //zero-center position on signal
  int32  dc_shift_size;      //size displayed signal
  int32  dc_shift_value;     //adjust measurement values
  
  //Measurements
  int32  minDC;
  int32  maxDC;
  int32  centerDC;
  int32  peakpeakDC;
  
  int32  min;
  int32  max;
  int32  average;
  int32  center;
  int32  peakpeak;
  uint32 rms;
  uint32 frequencyvalid;
  uint32 frequency;
  uint32 lowtime;
  uint32 hightime;
  uint32 periodtime;
  
  //Frequency determination work variables
  uint32 highlevel;
  uint32 lowlevel;
  uint32 state;
  uint32 zerocrossings;
  uint32 lowsamplecount;
  uint32 lowdivider;
  uint32 highsamplecount;
  uint32 highdivider;
  uint32 previousindex;
  
  //Auto ranging space
  uint32 maxscreenspace;
  
  //Calibration measurement data
  uint32 rawaverage;
  uint32 adc1rawaverage;
  uint32 adc2rawaverage;
  
  //Sample data
  uint8 *tracebuffer;
  uint8 *buffer;
  uint8 *tmp_tracebuffer;
  
  //Screen data
  PDISPLAYPOINTS tracepoints;
  uint32         noftracepoints;
  
  //Sample gathering options
  uint8 checkfirstadc;
  uint8 enabletrigger;
  
  //FPGA commands
  uint8 enablecommand;            //Needs to be set to 0x02 for channel 1 and 0x03 for channel 2
  uint8 couplingcommand;          //Needs to be set to 0x34 for channel 1 and 0x37 for channel 2
  uint8 voltperdivcommand;        //Needs to be set to 0x33 for channel 1 and 0x36 for channel 2
  uint8 offsetcommand;            //Needs to be set to 0x32 for channel 1 and 0x35 for channel 2
  uint8 adc1command;              //Needs to be set to 0x20 for channel 1 and 0x22 for channel 2
  uint8 adc2command;              //Needs to be set to 0x21 for channel 1 and 0x23 for channel 2
  uint8 averagecommand;           //Needs to be set to 0x24 for channel 1 and 0x26 for channel 2
  
  //Channel color
  uint32 color;
  
  //Channel button and menu
  uint32 buttonxpos;
  uint32 menuxpos;
  uint32 voltdivypos;
  uint32 touchedcolor;
  
  //long time base
  uint32    sample1;
  uint32    sample2;
    
  int8 *buttontext;
};

//----------------------------------------------------------------------------------------------------------------------------------

struct tagScopeSettings
{
  CHANNELSETTINGS channel1;
  CHANNELSETTINGS channel2;
  
  CHANNELSETTINGS ch_ref1;
  CHANNELSETTINGS ch_ref2;
  CHANNELSETTINGS ch_ref3;
  CHANNELSETTINGS ch_ref4;
  
  CHANNELSETTINGS ch_ref5;
  CHANNELSETTINGS ch_ref6;
  CHANNELSETTINGS ch_ref7;
  CHANNELSETTINGS ch_ref8;
  
  uint8  ref1;
  uint8  ref2;
  uint8  ref3;
  uint8  ref4;
  uint8  ref5;
  uint8  ref6;
  uint8  ref7;
  uint8  ref8;
  
  //Sample data
  uint8 *math_tracebuffer;  //for mathematic function 

  //uint8  set_memory_deep;   //Actual sample memory deep, value in samplecount
  uint32 samplecount;       //Number of samples in trace buffer  //bolo uint16
  uint32 nofsamples;        //Number of samples to read from the FPGA
  
  uint8  samplerate;
  uint8  timeperdiv;         //for time base
  
  uint8  triggermode;        //0-auto mode, 1- single mode, 2-normal mode
  uint8  triggeredge;
  uint8  triggerchannel;
  uint16 triggerlevel;                  //Actual trigger level set to the FPGA
  int32  triggerhorizontalposition;     //uint16   //Position on screen of the trigger point in the signal displaying
  uint16 triggerverticalposition;       //Screen position of the trigger level indicator
  uint8  trigger_position_mem;          //Actual position trigger on memory (25% 50% 75%)
  
  uint32  trigger_A;
#if 0 //v1.01f6: trigger_B removed (a test only: never set, the FPGA compares core A only)
  uint32  trigger_B;
#endif
  
  uint32  FPGA_trigger_point;

  
  uint8 samplemode;                     //New for mode select in the fpga_do_conversion function
   
  uint32    count;          //long time base, buffer count
  uint32    xpos;           //long time base
  uint32    lastx;          //long time base
  
  uint8 movespeed;
  //uint8 genmode;
  
  uint8 math;
    
  uint8 rightmenustate;
  uint8 waveviewmode;
  
  uint8 batterychargelevel;
  uint8 batterycharging;
  uint8 runstate;
  uint8 conversion_done;     //flag for conversion, 0-start, 1-conversion done
  uint8 display_data_done;   //flag data displayed, 1-for next conversion ready
  
  uint8 screenbrightness;
  uint8 gridbrightness;
  uint8 gridenable;
  uint8 alwaystrigger50;
  uint8 xymodedisplay;
  uint8 confirmationmode;
  uint8 long_mode;            //flag long_time base 1-active, 0-sort_time base
  uint8 average_mode;         //flag for average display data
  uint8 long_memory;          //flag for long memory. 1-long memory & long trigger
  
  uint8 ACQ_trace;            //flag for choice trace. 0-linear, 1-peak, 2-sine x
  
  uint8 new_autosetup;        //flag switch between old and 1-new autosetup
  uint8 maxlight;             //flag switch between user setting backlight or 1-max backlight
  uint8 ref_on_startup;       //flag on reference waveforms on startup, 1 active
  
  uint8 lockcursors;          //flag for lock move cursors
  uint8 transparentmeasures;  //v1.00s4: measurement tiles drawn without a filled background (signal visible through them)
  uint8 csvexport;            //v1.00v3: CSV next to saved files, bits CSV_EXPORT_*
  uint8 thicktrace;           //v1.00w5: 0 traces 1 pixel wide, 1 traces 2 pixels wide
  uint8 persistence;          //v1.00w6: trace persistence 0 off, 1 = 1 s, 2 = 3 s, 3 infinite (PERSIST_*)
  uint8 trigposmin;           //v1.00x9: trigger position Min in % of the record (0..45, 5 % steps)
  uint8 trigposmax;           //v1.00x9: trigger position Max in % of the record (55..100, 5 % steps)
  uint8 trighyst;             //v1.00x9: trigger hysteresis in ADC codes (FPGA 0x2050 write 0x19), 0 = off
  uint8 bodehint_off;         //v1.00y6: 1 = no start hint in the frequency response view
  uint8 tapvdiv_off;          //v1.00y6: 1 = a tap at the top / bottom edge of the trace area does not change the V/div
  uint8 startpic_off;         //v1.01f6: 1 = no startup picture (scope.bmp) at power on
  uint8 autosinx_off;         //v1.01d5: 1 = trace mode Auto joins the samples with lines (no Sin x) with fewer samples than pixels
  uint8 startlastview;        //v1.00z4: 1 = start in the view active at power off (scope, spectrum, frequency response)
  uint8 lastview;             //v1.00z4: the view at power off, LAST_VIEW_*
  uint16 rollmemory;          //v1.00z4: record length of the logger roll (port), own setting next to samplecount
  uint8 timecursorsenable;
  uint8 voltcursorsenable;
  
  uint16 timecursor1position;
  uint16 timecursor2position;
  
  uint16 voltcursor1position;
  uint16 voltcursor2position;
  
  uint8 hide_values_CH1;       //Hidden display of selected measured values on the display
  uint8 hide_values_CH2;       //Hidden display of selected measured values on the display
  
  uint32 measures_color1;
  uint32 measures_color2;
  uint8 source1_measures;
  uint8 source2_measures;
  
  uint8 measuresstate[10][12];  //2-12, new ref1-8
};

//----------------------------------------------------------------------------------------------------------------------------------

struct tagFPGASettings
{
  uint8     gen_enable;   
  uint8     gen_wave_select;
  uint32    gen_freq;  
  uint8     gen_duty;
  uint16    gen_ampl; 
  uint16    gen_offset; 
  uint16    gen_phase; 
  
  uint16    totalsamples;           //Set max samples in FPGA
  uint16    settriggerpoint;        //Set start triger point in FPGA
  uint16    en_holdoff_trigger;     //Set hold off time in FPGA
  uint16    value_holdoff_trigger;  //Set hold off time in FPGA //32bit
  
  
  uint8     fw_FPGA;              //1- firmware in fpga is fnirsi, 2 is EF2-PECO, 3 is AL3-PECO, 4 is EP4
  uint16    fpga_version;         //v1.00x3: the word read with 0x06
  uint16    fpga_revision;        //v1.00x3: the low three digits of an EF2 version read decimally (0x2050 -> 50)
  uint32    holdoff_ticks;        //v1.00x5: trigger hold-off in 5 ns clocks as the FPGA takes it (0x1B), 0 = none set
  uint16    adc_capsel;           //v1.00y1: ADC capture stages (0x2050 write 0x63) from the calibration, 0 = not calibrated

};

//v1.00x3: EF2 versions are 0x2zzz with decimal digits z. 0x2000 = own design (6144 words); 0x2050 and later = the
//port of MCP's 0x153F (8192 words, hold-off 0x1B, square generator 0x6C / 0x6D instead of the DDS 0x51 / 0x52;
//no segments, hardware averaging, FIR, counter or trigger types - the firmware does not use them)
#define FPGA_EF2_PORT_REV        50
//#define FPGA_IS_EF2_PORT()       ((fpgasettings.fw_FPGA == 2) && (fpgasettings.fpga_revision >= FPGA_EF2_PORT_REV))
//v1.00y4: the same port also for AL3 (0x3050 = the 0x2050 code on AL3): family 2 or 3 with revision >= 50
#define FPGA_IS_153F_PORT()      (((fpgasettings.fw_FPGA == 2) || (fpgasettings.fw_FPGA == 3)) && (fpgasettings.fpga_revision >= FPGA_EF2_PORT_REV))

//----------------------------------------------------------------------------------------------------------------------------------

struct tagThumbnailData
{
  int8  filename[33]; 
  uint8 channel1enable;
  uint8 channel2enable;
  uint8 channel1traceposition;
  uint8 channel2traceposition;
  uint8 triggerverticalposition;
  uint8 triggerchannel;  
  uint8 triggerhorizontalposition;
  uint8 xydisplaymode;
  uint8 long_mode;
  uint8 disp_xstart;
  uint8 disp_xend;
  uint8 channel1data[VIEW_ITEM_TRACE_POINTS];
  uint8 channel2data[VIEW_ITEM_TRACE_POINTS];
};

//----------------------------------------------------------------------------------------------------------------------------------

struct tagPathInfo
{
  char   *name;
  uint32  length;
};

//----------------------------------------------------------------------------------------------------------------------------------

struct tagScreenTimeCalcData
{
  uint32 mul_factor;
  uint8  time_scale;
  uint8  freq_scale;
};

//----------------------------------------------------------------------------------------------------------------------------------

struct tagVoltCalcData
{
  uint32 mul_factor;
  uint8  volt_scale;
};

//----------------------------------------------------------------------------------------------------------------------------------

struct tagFreqCalcData
{
  uint32 sample_rate;
  uint8  freq_scale;
};
        
//----------------------------------------------------------------------------------------------------------------------------------

struct tagTimeCalcData
{
  uint32 mul_factor;
  uint8  time_scale;
};
        
//----------------------------------------------------------------------------------------------------------------------------------
//Linker variables
//----------------------------------------------------------------------------------------------------------------------------------

//v1.01f2: manual DC offset
extern uint8  scope_ofs_mode[2];      //1: the V+ / V- buttons of the channel set the DC offset (Offset + / -)
extern int16  scope_dc_saved_mv[2];   //the DC offset kept during AC coupling, mV at the input (probe 1x)
extern uint8  scope_dc_saved_ok[2];   //scope_dc_saved_mv holds a value

extern uint8 BSS_START;
extern uint8 BSS_END;

//----------------------------------------------------------------------------------------------------------------------------------
//Timer data
//----------------------------------------------------------------------------------------------------------------------------------

extern volatile uint32  timer0ticks;
extern volatile uint16  timerRTC;
//extern volatile uint32   timerHOLD;
//extern volatile uint32   timerH;

//----------------------------------------------------------------------------------------------------------------------------------
//CH340 serial data
//----------------------------------------------------------------------------------------------------------------------------------
extern volatile uint16  curchar;

//----------------------------------------------------------------------------------------------------------------------------------
//Touch data
//----------------------------------------------------------------------------------------------------------------------------------

#ifndef USE_TP_CONFIG
extern uint8 tp_config_data[186];

extern uint32 xscaler;
extern uint32 yscaler;
#endif

extern uint8  havetouch;
extern uint16 xtouch;
extern uint16 ytouch;

extern uint16 xtouch_tmp;       //len pre vyvojove ucely
extern uint16 ytouch_tmp;       //len pre vyvojove ucely

extern uint8 xswap;
extern uint8 yswap;

extern uint8 config_valid;

extern uint8 boot_menu_start;

//----------------------------------------------------------------------------------------------------------------------------------
//RTC DS3231 data
//----------------------------------------------------------------------------------------------------------------------------------

extern uint8 hour;
extern uint8 minute;
extern uint8 sec;
extern uint8 day;
extern uint8 month;
extern uint8 year;

extern char     buffertime[9];
extern char     filenameRTC[32];

extern uint8    onoffRTC;           //1-RTC on, time stamp for file and thumbnail
extern uint8    tag_in_BMP;         //1-time stamp or name file in picture BMP
extern uint8    rtc_present;        //v1.01c3: 1-the clock chip answered (rtc_probe), RAM only
extern uint8    rtc_type;           //v1.01c3: RTC_TYPE_NONE / RTC_TYPE_DS3231 / RTC_TYPE_DS1307 (DS3231.h)
/*
extern  int32    offset;
extern  int32    max1;
extern  int32    min1;    
extern  int32    p2p1; 
extern  int32    center1x;
*/
//----------------------------------------------------------------------------------------------------------------------------------
//State machine data
//----------------------------------------------------------------------------------------------------------------------------------

extern uint8 mounted_to_PC; //flag DSO (MSC) is connected and mounted to PC

extern uint16 previousxtouch;
extern uint16 previousytouch;

extern uint16 xtouchdisplacement;
extern uint16 ytouchdisplacement;

extern uint16 maxdisplacement;

extern uint8 touchstate;

extern uint32 previoustimerticks;

extern uint8 systemsettingsmenuopen;
extern uint8 screenbrightnessopen;
extern uint8 gridbrightnessopen;
extern uint8 othersettingsopen;
extern uint8 calibrationopen;
extern uint8 RTCsettingsopen;

extern uint8 diagnosticmenuopen;

extern uint8 channelmenuopen;
extern uint8 refmenuopen;
extern uint8 mathmenuopen;
extern uint8 refmode;
extern uint8 mathmode;
extern uint8 trig_inv_screen;     //v1.01h9
extern uint8 trig_keep_volts;     //v1.01i1
extern uint8 save_ask_name;       //v1.01i1
extern uint8 usb_photo_format;    //v1.01k1
extern uint8 ref_show_name;       //v1.01i1
extern uint8 hmove_bar_only;      //v1.01i4
extern uint8 channelA;
extern uint8 channelB;

extern uint8 triggermenuopen;  
extern uint8 holdoffmenuopen;             
        

extern uint8 genmenuopen;                  
extern uint8 freqmenuopen;                 
extern uint8 dutymenuopen;                 
extern uint8 amplmenuopen;                 
extern uint8 offsetmenuopen;              
extern uint8 phasemenuopen;                

extern uint8 keymenuopen; 

extern uint8 calibrationfail;
extern uint8 triggerlong;
extern uint8 trig_waiting;          //v1.00z1
extern uint8 conv_pending;          //v1.00z1
extern uint32 conv_start_ticks;     //v1.00z1
extern uint8 trigger50;
extern uint8 restore;


extern uint8 dc_shift_cal;
extern uint8 reload_cal_data;

extern uint8 USB_CH340; 
extern uint8 dev_mode;

/*
 extern uint8 ref1_sample;
extern uint8 ref2_sample;
extern uint8 ref3_sample;
extern uint8 ref4_sample;
 */
extern uint8 math_sample;

//extern uint8 ref_ch2_sample;

//extern uint8 tmp_ACQ_mode; 
//extern uint8 long_timebase;

//----------------------------------------------------------------------------------------------------------------------------------
//Scope data
//----------------------------------------------------------------------------------------------------------------------------------

extern FATFS fs;

extern SCOPESETTINGS    scopesettings;
extern FPGASETTINGS     fpgasettings;

extern CHANNELSETTINGS  calibrationsettings;

extern SCOPESETTINGS    savedscopesettings1;
extern SCOPESETTINGS    savedscopesettings2;

extern uint32 channel1tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];

extern uint32 channel1tracebufferAVG[MAX_SAMPLE_BUFFER_SIZE];

//extern uint32 channel1_ref1_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
//extern uint32 channel1_ref2_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
//extern uint32 channel1_ref3_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
//extern uint32 channel1_ref4_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];

//extern uint32 channel1_tmp_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];

extern DISPLAYPOINTS channel1pointsbuffer[TRACE_POINTS_MAX];
//-------------------------------------------------------------
extern uint32 channel2tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];

extern uint32 channel2tracebufferAVG[MAX_SAMPLE_BUFFER_SIZE];

//extern uint32 channel2_ref1_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
//extern uint32 channel2_ref2_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
//extern uint32 channel2_ref3_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
//extern uint32 channel2_ref4_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];

//extern uint32 channel2_tmp_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];

extern DISPLAYPOINTS channel2pointsbuffer[TRACE_POINTS_MAX];
//-------------------------------------------------------------

extern uint32 ref1_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
extern uint32 ref2_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
extern uint32 ref3_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
extern uint32 ref4_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];

extern uint32 ref5_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
extern uint32 ref6_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
extern uint32 ref7_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];
extern uint32 ref8_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];

extern DISPLAYPOINTS ref1pointsbuffer[730];      //Buffer to store the x,y positions of the trace on the display
extern DISPLAYPOINTS ref2pointsbuffer[730];      //Buffer to store the x,y positions of the trace on the display
extern DISPLAYPOINTS ref3pointsbuffer[730];      //Buffer to store the x,y positions of the trace on the display
extern DISPLAYPOINTS ref4pointsbuffer[730];      //Buffer to store the x,y positions of the trace on the display

extern DISPLAYPOINTS ref5pointsbuffer[730];      //Buffer to store the x,y positions of the trace on the display
extern DISPLAYPOINTS ref6pointsbuffer[730];      //Buffer to store the x,y positions of the trace on the display
extern DISPLAYPOINTS ref7pointsbuffer[730];      //Buffer to store the x,y positions of the trace on the display
extern DISPLAYPOINTS ref8pointsbuffer[730];      //Buffer to store the x,y positions of the trace on the display

extern uint32 math_channel_tracebuffer[UINT32_SAMPLE_BUFFER_SIZE];

extern uint16 thumbnailtracedata[730]; 

extern uint16 settingsworkbuffer[256];

//New variables for trace displaying
extern double disp_xpos_per_sample;
extern double disp_sample_step;

extern int32 disp_first_sample;

extern uint32 AVG_trigger;
extern uint32 AVG_trigger1;
extern uint32 disp_have_trigger;
extern uint32 disp_trigger_index;
extern int32  disp_trigger_x;     //v1.01h9

extern int32 disp_xstart;
extern int32 disp_xend;

//----------------------------------------------------------------------------------------------------------------------------------
//Distances of touch point to traces and cursors
//----------------------------------------------------------------------------------------------------------------------------------

extern uint16 distance_channel_1;
extern uint16 distance_channel_2;

extern uint16 distance_trigger_level;

extern uint16 distance_time_cursor_left;
extern uint16 distance_time_cursor_right;

extern uint16 distance_volt_cursor_top;
extern uint16 distance_volt_cursor_bottom;

extern uint16 distance_ch_ref_1;
extern uint16 distance_ch_ref_2;
extern uint16 distance_ch_ref_3;
extern uint16 distance_ch_ref_4;
extern uint16 distance_ch_ref_5;
extern uint16 distance_ch_ref_6;
extern uint16 distance_ch_ref_7;
extern uint16 distance_ch_ref_8;

//----------------------------------------------------------------------------------------------------------------------------------
//Previous trace and cursor settings
//----------------------------------------------------------------------------------------------------------------------------------

extern uint16 previous_channel_1_offset;
extern uint16 previous_channel_2_offset;

extern uint16 previous_trigger_level_offset;

extern int32 previous_trigger_point_position;//uint16
//extern float previous_trigger_point_position;//uint16

extern uint16 previous_left_time_cursor_position;
extern uint16 previous_right_time_cursor_position;

extern uint16 previous_top_volt_cursor_position;
extern uint16 previous_bottom_volt_cursor_position;

extern uint16 previous_ch_ref1_position;
extern uint16 previous_ch_ref2_position;
extern uint16 previous_ch_ref3_position;
extern uint16 previous_ch_ref4_position;
extern uint16 previous_ch_ref5_position;
extern uint16 previous_ch_ref6_position;
extern uint16 previous_ch_ref7_position;
extern uint16 previous_ch_ref8_position;

//----------------------------------------------------------------------------------------------------------------------------------
//Calibration data
//----------------------------------------------------------------------------------------------------------------------------------

extern uint32 samplerateindex;

//Average data for calibration calculations
extern uint32 samplerateaverage[2][6];

//Single ADC bit dc offset step per input sensitivity setting
extern uint32 sampleratedcoffsetstep[2][6];

//----------------------------------------------------------------------------------------------------------------------------------
//Predefined data
//----------------------------------------------------------------------------------------------------------------------------------

extern const int8 *volt_div_texts[7][7];//3-7
extern const int16 volt_div_texts_x_offsets[7][7];//21

//extern const int8 *volt_div_texts[7][12];//3-7
//extern const int16 volt_div_texts_x_offsets[7][12];//21

extern const int8 *ampere_div_texts[7][7];
//extern const int8 ampere_div_texts_x_offsets[49];

//extern const uint32 timebase_settings[24];
extern const uint32 timebase_settings[35];//35 33

extern const uint32 sample_rate_settings[29];//18

extern const float sample_time_converters[18];

//extern const uint32 time_per_div_matching[33];
extern const uint32 time_per_div_matching[24];

//extern const uint32 samplerate_for_autosetup[4];//4
#define AUTOSETUP_RATES   6     //v1.00y8
extern const uint32 samplerate_for_autosetup[AUTOSETUP_RATES];

extern const SCREENTIMECALCDATA screen_time_calc_data[35];

//extern const SCREENTIMECALCDATA screen_time_calc_data[24];

extern const VOLTCALCDATA volt_calc_data[7][7];//3-7

extern const int32 signal_adjusters[7];

extern const int32 multiply; 
//extern int32 multiply; 

extern const FREQCALCDATA freq_calc_data[29];//18

extern const TIMECALCDATA time_calc_data[29];//18

extern const char *magnitude_scaler[8];

extern const int32 vertical_scaling_factors[7][7];

extern const PATHINFO view_file_path[VIEW_MAX_TYPES];
extern const char     view_file_extension[VIEW_MAX_TYPES][5];
extern const char    *thumbnail_file_names[VIEW_MAX_TYPES];

extern const uint8 bmpheader[PICTURE_HEADER_SIZE];

extern const uint32 frequency_per_div[35];//33
//extern const uint32 frequency_per_div[24];

extern const uint32 sample_rate[29];//18 25 27

//extern const uint8 time_per_div_sample_rate[24];
extern const uint8 time_per_div_sample_rate[35];//33

extern const uint8 time_per_div_sample_rate_15k[35];//33


extern const uint8 sample_rate_time_per_div[18];//18
//extern const uint8 viable_time_per_div[18][24];
extern const uint8 viable_time_per_div[29][35];//18 a 33

//extern const int8 *L_time_div_texts[9];

//extern const int8 *time_div_texts[24];
//extern const int8 time_div_text_x_offsets[24];

extern const int8 *time_div_texts[35];//33
extern const int8 time_div_text_x_offsets[35];//33

extern const int8 *acquisition_speed_texts[29];//18
extern const int8 acquisition_speed_text_x_offsets[29];//18

extern const int8 *memory_deep_texts[5];
extern const int8 memory_deep_texts_x_offsets[5];

//v1.00v8: trace modes 0 Linear, 1 Dots, 2 Peak, 3 Pro (first column), 4 Auto, 5 Sin x (new column, 2 rows still free)
//#define TRACE_MODES                        6
#define TRACE_MODES                        7          //v1.00w3: + 6 Hi-Res (1 row still free)
#define TRACE_MODE_AUTO                    4
#define TRACE_MODE_SINX                    5
#define TRACE_MODE_HIRES                   6
extern const int8 *trace_texts[TRACE_MODES];//18
extern const int8 trace_texts_x_offsets[TRACE_MODES];//18

//v1.00w2: average_mode 0 off, 1 = 2, 2 = 4, 3 = 8, 4 = 16 records (count = 1 << average_mode)
#define AVERAGE_MODES                      5

//v1.00w6: persistence 0 off, 1 = 1 s, 2 = 3 s, 3 infinite
#define PERSIST_MODES                      4
#define PERSIST_INFINITE                   3

//v1.00x9: trigger position Min / Max defaults (%) and the hysteresis limit (ADC codes)
#define TRIG_POS_MIN_DEFAULT              10
#define TRIG_POS_MAX_DEFAULT              90
#define TRIG_HYST_MAX                     15//25//50

extern const int8 *keyboard_texts[20];//18
extern const int8 keyboard_texts_x_offsets[20];//18

extern const char *measurement_names[12];

//----------------------------------------------------------------------------------------------------------------------------------
//For touch filtering on slider movement
//----------------------------------------------------------------------------------------------------------------------------------

extern uint16 prevxtouch;

//----------------------------------------------------------------------------------------------------------------------------------
//Data for picture and waveform view mode
//----------------------------------------------------------------------------------------------------------------------------------

extern FIL     viewfp;
extern DIR     viewdir;
extern FILINFO viewfileinfo;

extern char viewfilename[33];//32 v0.26r4 change

extern uint8 viewactive;

extern uint8 viewtype;

extern uint8 viewselectmode;
extern uint8 viewpage;
extern uint8 viewpages;
extern uint8 viewitemsonpage;

extern uint8 viewbottommenustate;

extern uint16 viewcurrentindex;

extern uint16 viewavailableitems;

extern uint8 viewitemselected[VIEW_ITEMS_PER_PAGE];

extern THUMBNAILDATA viewthumbnaildata[VIEW_MAX_ITEMS];

extern uint16 viewfilenumberdata[VIEW_MAX_ITEMS];

extern uint8 viewbitmapheader[PICTURE_HEADER_SIZE];

extern uint32 viewfilesetupdata[VIEW_NUMBER_OF_SETTINGS];

//----------------------------------------------------------------------------------------------------------------------------------
//Display data
//----------------------------------------------------------------------------------------------------------------------------------

//This first buffer is defined as 32 bits to be able to write it to file
extern uint32 maindisplaybuffer[SCREEN_SIZE / 2];

extern uint16 displaybuffer1[SCREEN_SIZE];
extern uint16 displaybuffer2[SCREEN_SIZE];
extern uint16 displaybuffer3[SCREEN_SIZE];
extern uint16 displaybuffertmp[SCREEN_SIZE];
extern uint16 displaybuffer4[SCREEN_SIZE];   //v1.00s5: the screen under the full screen settings page

extern uint16 gradientbuffer[SCREEN_HEIGHT];

extern char measurementtext[20];

//----------------------------------------------------------------------------------------------------------------------------------
//Fonts
//----------------------------------------------------------------------------------------------------------------------------------

extern FONTDATA font_0;
extern FONTDATA font_2;
extern FONTDATA font_3;
extern FONTDATA font_4;
extern FONTDATA font_5;

//----------------------------------------------------------------------------------------------------------------------------------
//Icons
//----------------------------------------------------------------------------------------------------------------------------------

extern const uint8 system_settings_icon[];
extern const uint8 Other_settings_icon[];
extern const uint8 Right_drop_menu_icon[];
//extern const uint8 Right_drop_menu_icon1[];
extern const uint8 Generator_menu_icon[];
//extern const uint8 Generator_menu_icon1[];
extern const uint8 picture_view_icon[];
extern const uint8 waveform_view_icon[];
extern const uint8 diagnostic_view_icon[];
extern const uint8 usb_icon[];
extern const uint8 screen_brightness_icon[];
extern const uint8 light_icon[];
extern const uint8 grid_brightness_icon[];
extern const uint8 trigger_50_percent_icon[];
extern const uint8 baseline_calibration_icon[];
extern const uint8 x_y_mode_display_icon[];
extern const uint8 confirmation_icon[];
extern const uint8 RTC_icon[];
extern const uint8 Left_icon[];
extern const uint8 Right_icon[];
extern const uint8 return_arrow_icon[];
extern const uint8 Up_icon[];        //v1.00s9
extern const uint8 Down_icon[];      //v1.00s9
extern const uint8 left_REF_pointer_icon[];
extern const uint8 left_pointer_icon[];
extern const uint8 right_pointer_icon[];
extern const uint8 top_pointer_icon[];
extern const uint8 select_sign_icon[];
extern const uint8 waste_bin_icon[];
extern const uint8 previous_picture_icon[];
extern const uint8 next_picture_icon[];

//----------------------------------------------------------------------------------------------------------------------------------

extern const uint8 letter_c_icon[];
extern const uint8 letter_e_icon[];
extern const uint8 letter_o_icon[];
extern const uint8 letter_p_icon[];
extern const uint8 letter_s_icon[];

//----------------------------------------------------------------------------------------------------------------------------------

#endif /* VARIABLES_H */

