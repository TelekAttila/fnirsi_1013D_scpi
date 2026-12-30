//----------------------------------------------------------------------------------------------------------------------------------
// Remote control over the USB serial port: the '#' commands. Everything else is passed to the
// SCPI interpreter (scpi.c). Called from usb_CDC_service() for every complete command line.
// Command reference: docs/COMMANDS.md
//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"
#include "variables.h"
#include "fnirsi_1013d_scope.h"
#include "scope_functions.h"
#include "statemachine.h"
#include "menu.h"
#include "touchpanel.h"
#include "timer.h"
#include "fpga_control.h"
#include "sd_card_interface.h"
#include "display_lib.h"
#include "usb_interface.h"
#include "cdc_class.h"
#include "PC_interface.h"
#include "scpi.h"
#include "remote.h"

//----------------------------------------------------------------------------------------------------------------------------------

//Installing a scope program on the SD card over USB ("#FWBUF" / "#FWSECTOR" commands).
//The boot loader loads the scope program from this sector on; the image starts with its eGON header.
#define SCOPE_PROGRAM_START_SECTOR   750
#define SCOPE_PROGRAM_MAX_SECTORS    4096    //2 MB, far more than an image needs

//"#SDWRITE" may write the firmware area of the card only: the boot loader and updater (sectors
//16..707) and the scope program (750 on). The partition table (sector 0), the calibration,
//settings and display configuration sectors (708..710) and the file partition are out of reach.
#define FIRMWARE_AREA_FIRST_SECTOR   16
#define FIRMWARE_AREA_LAST_SECTOR    707
#define BOOT_LOADER_START_SECTOR     16
#define UPDATER_START_SECTOR         80

//1 when the sector buffer may be written to this card sector
static uint8 usb_firmware_sector_allowed(uint32 sector)
{
#if DEV_BUILD
    //Development build: the settings sector too, to put back the settings of the firmware on the card
    if (sector == SETTINGS_SECTOR)
        return 1;
#endif

    if (sector >= FIRMWARE_AREA_FIRST_SECTOR && sector <= FIRMWARE_AREA_LAST_SECTOR)
        return 1;

    return (sector >= SCOPE_PROGRAM_START_SECTOR && sector < SCOPE_PROGRAM_START_SECTOR + SCOPE_PROGRAM_MAX_SECTORS);
}

//1 when the sector buffer is fit to be the first sector of a program: it carries the eGON
//header mark, or is all zero (which makes the boot ROM / boot loader skip the program)
static uint8 usb_sector_buffer_is_header(const uint8 *buffer)
{
    if (memcmp(&buffer[4], "eGON.", 5) == 0)
        return 1;

    for (uint32 n = 0; n < 512; n++)
        if (buffer[n]) return 0;

    return 1;
}

//One sector of the new program, filled by "#FWBUF" and written by "#FWSECTOR"
static uint8 fw_sector[512];
static uint8 fw_verify[512];

static int32 usb_hex_digit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

//Adler-32 checksum, the same as zlib.adler32 on the PC
static uint32 usb_adler32(const uint8 *data, uint32 length)
{
    uint32 a = 1;
    uint32 b = 0;

    while (length--)
    {
        a = (a + *data++) % 65521;
        b = (b + a) % 65521;
    }

    return (b << 16) | a;
}
//--------------------------------------------------------------------
//  Small helpers for the real settings get/set USB commands
//--------------------------------------------------------------------

//Parse a non-negative decimal integer, stopping at the first non-digit
static uint32 usb_parse_uint(const char *s)
{
    uint32 val = 0;
    while (*s >= '0' && *s <= '9')
    {
        val = (val * 10) + (uint32)(*s - '0');
        s++;
    }
    return val;
}

//Skip to the character right after the next comma, or to the terminator if there is none
static const char *usb_skip_to_next_arg(const char *s)
{
    while (*s && *s != ',') s++;
    if (*s == ',') s++;
    return s;
}

static void usb_CDC_send_decimal(uint32 value)
{
    char buf[11];   //max uint32 is 10 digits, plus the terminator
    int i = 10;

    buf[10] = 0;
    do
    {
        i--;
        buf[i] = '0' + (value % 10);
        value /= 10;
    } while (value && i > 0);

    usb_CDC_send_text(&buf[i]);
}

//Set run (1) or stop (0) the way the on-screen RUN/STOP button does it, so the screen
//shows the new state too. Returns 0 in waveform view mode, where that button does not exist.
uint8 usb_set_run_state(uint8 run)
{
    if (scopesettings.waveviewmode)
        return 0;

    if (scopesettings.runstate != run)
    {
        scopesettings.runstate = run;

        scope_run_stop_button(0);

        if (run)
        {
            if (scopesettings.long_mode) scope_preset_values();

            scope_acqusition_settings(0);

            match_volt_per_div_settings(&scopesettings.channel1);
            match_volt_per_div_settings(&scopesettings.channel2);
        }

        scope_run_stop_text();
    }

    return 1;
}

//Switch a channel on or off. Same side effects as the touch handler: this does not gate the
//FPGA front end directly, only reassigns the trigger source if needed.
void usb_set_channel_enable(PCHANNELSETTINGS settings, uint8 enable)
{
    enable = (enable != 0);

    if (settings->enable != enable)
    {
        settings->enable = enable;
        fpga_swap_trigger_channel();
        scope_calculate_trigger_vertical_position();
    }
}

//Set the time per div index the way a tap on the screen does (scope_set_timebase): while
//running the sample rate follows, while stopped only the displayed zoom changes. Only the
//short time base (11 = 200ms/div .. 34 = 5ns/div) can be set; returns 0 for anything else.
uint8 usb_set_time_base(uint32 index)
{
    if (index < 11 || index > 34 || scopesettings.waveviewmode)
        return 0;

    scopesettings.timeperdiv = (uint8)index;
    scope_set_timebase();

    return 1;
}

static void usb_CDC_send_signed(int32 value)
{
    if (value < 0)
    {
        usb_CDC_send_text("-");
        value = -value;
    }

    usb_CDC_send_decimal((uint32)value);
}

//One ",<prefix><name>=value" field of the "#WAVE" header line
static void usb_wave_prefixed_field(const char *prefix, const char *name, int32 value)
{
    usb_CDC_send_text(",");
    usb_CDC_send_text(prefix);
    usb_CDC_send_text(name);
    usb_CDC_send_text("=");
    usb_CDC_send_signed(value);
}

static void usb_wave_field(const char *name, int32 value)
{
    usb_wave_prefixed_field("", name, value);
}

//The fields of one channel in the "#WAVE" header line. They are the inputs of the
//firmware's own voltage calculation (fpga_read_sample_data and scope_display_voltage):
//  value = sample + DCRAW - 128
//  value = (value * CAL) >> 21
//  value = (value * VSF) / 10000                  only when VDIV and SVDIV differ
//  volts = value * MUL * 0.01 * 1000^(SCALE - 4)
static void usb_wave_channel_fields(const char *prefix, PCHANNELSETTINGS settings)
{
    const VOLTCALCDATA *vcd = &volt_calc_data[settings->magnification][settings->displayvoltperdiv];
    int32 dcraw = 0;

    #define WAVE_FIELD(name, value)  usb_wave_prefixed_field(prefix, name, (int32)(value))

    if (settings->dc_shift_value)
        dcraw = (settings->dcoffset * 100) / settings->dc_shift_value;

    WAVE_FIELD("EN",    settings->enable);
    WAVE_FIELD("COUP",  settings->coupling);
    WAVE_FIELD("PROBE", settings->magnification);
    WAVE_FIELD("INV",   settings->invert);
    WAVE_FIELD("VDIV",  settings->displayvoltperdiv);
    WAVE_FIELD("SVDIV", settings->samplevoltperdiv);
    WAVE_FIELD("CAL",   settings->input_calibration[settings->samplevoltperdiv]);
    WAVE_FIELD("VSF",   vertical_scaling_factors[settings->displayvoltperdiv][settings->samplevoltperdiv]);
    WAVE_FIELD("MUL",   vcd->mul_factor);
    WAVE_FIELD("SCALE", vcd->volt_scale);
    WAVE_FIELD("DCRAW", dcraw);
    WAVE_FIELD("POS",   settings->traceposition);
    WAVE_FIELD("MIN",   settings->min);
    WAVE_FIELD("MAX",   settings->max);
    WAVE_FIELD("AVG",   settings->average);
    WAVE_FIELD("PP",    settings->peakpeak);

    #undef WAVE_FIELD
}
//----------------------------------------------------------------------------------------------------------------------------------

uint8 remote_quiet(void)
{
    return scpi_get_rigol_identity();
}

//----------------------------------------------------------------------------------------------------------------------------------

uint8 remote_is_command(const char *line)
{
    const char *p = line;

    //Empty line and "p": the firmware's own
    if (line[0] == 0 || (line[0] == 'p' && line[1] == 0))
        return 0;

    //A letter a..k with nothing but digits after it: the firmware's own test values
    if (line[0] >= 'a' && line[0] <= 'k')
    {
        p++;
        while (*p >= '0' && *p <= '9') p++;
        if (*p == 0) return 0;
    }

    return 1;
}

//----------------------------------------------------------------------------------------------------------------------------------

static void remote_execute_line(char *rx_buffer);

//How long the PC may take to read one packet of a reply. The firmware's own limit (100 ms) is for
//text nobody asked for; a program that just sent a command is there, but may read a large reply slowly.
#define REMOTE_TX_TIMEOUT_MS   3000

void remote_execute(char *rx_buffer)
{
    uint32 saved_timeout = usb_cdc_tx_timeout_ms;

    //A complete command line from the PC proves this build can be reached over USB
    dev_session_confirm();

    usb_cdc_tx_timeout_ms = REMOTE_TX_TIMEOUT_MS;

    //Everything that is not one of the '#' commands is SCPI
    if (rx_buffer[0] != '#')
        scpi_execute(rx_buffer);
    else
        remote_execute_line(rx_buffer);

    usb_cdc_tx_timeout_ms = saved_timeout;
}

//----------------------------------------------------------------------------------------------------------------------------------

static void remote_execute_line(char *rx_buffer)
{

    if (0)
    {
    }
    else if (my_strcasecmp(rx_buffer, "#VER") == 0)
    {usb_CDC_send_text("V1.3.0C MOD V9B4\n"); usb_CDC_in_ep_callback();}
    else if (strncmp(rx_buffer, "#ECHO,", 6) == 0)
    {
        usb_CDC_send_text("#OK,");
        usb_CDC_send_text(&rx_buffer[6]);
        usb_CDC_send_text("\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#INFO") == 0)
    {
        usb_CDC_send_text("#OK,1013D\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#RUN") == 0)
    {
        if (usb_set_run_state(1)) usb_CDC_send_text("#OK,RUN\n");
        else                      usb_CDC_send_text("#ERR,WAVEVIEW\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#STOP") == 0)
    {
        if (usb_set_run_state(0)) usb_CDC_send_text("#OK,STOP\n");
        else                      usb_CDC_send_text("#ERR,WAVEVIEW\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#SINGLE") == 0)
    {
        //Arms a single capture: auto-stops itself once triggered (scope_functions.c)
        set_trigger_mode(1);
        usb_CDC_send_text("#OK,SINGLE\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,TIME,", 10) == 0)
    {
        //Index into time_div_texts: 11 (200ms/div) .. 34 (5ns/div)
        if (usb_set_time_base(usb_parse_uint(&rx_buffer[10]))) usb_CDC_send_text("#OK,SET\n");
        else                                                   usb_CDC_send_text("#ERR,RANGE\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,VDIV,", 10) == 0)
    {
        const char *p = &rx_buffer[10];
        uint32 ch  = usb_parse_uint(p);
        p = usb_skip_to_next_arg(p);
        uint32 idx = usb_parse_uint(p);
        if (idx > 6) idx = 6;     //input_calibration[7] has 7 entries

        PCHANNELSETTINGS settings = (ch == 2) ? &scopesettings.channel2 : &scopesettings.channel1;
        settings->displayvoltperdiv = (uint8)idx;
        match_volt_per_div_settings(settings);
        scope_channel_settings(settings, 0);   //show the new setting in the top bar
        usb_CDC_send_text("#OK,SET\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,COUP,", 10) == 0)
    {
        const char *p = &rx_buffer[10];
        uint32 ch  = usb_parse_uint(p);
        p = usb_skip_to_next_arg(p);
        uint32 val = usb_parse_uint(p);

        PCHANNELSETTINGS settings = (ch == 2) ? &scopesettings.channel2 : &scopesettings.channel1;
        settings->coupling = (val != 0);   //0-DC, 1-AC
        fpga_set_channel_coupling(settings);
        fpga_set_channel_offset(settings);
        usb_CDC_send_text("#OK,SET\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,PROBE,", 11) == 0)
    {
        //#SET,PROBE,ch,index: probe attenuation, index as in the channel menu:
        //0=0.5x 1=1x 2=10x 3=20x 4=50x 5=100x 6=1000x. Like the menu, this only
        //changes how voltages are shown and calculated, nothing is sent to the FPGA.
        const char *p = &rx_buffer[11];
        uint32 ch  = usb_parse_uint(p);
        p = usb_skip_to_next_arg(p);
        uint32 val = usb_parse_uint(p);

        if (ch < 1 || ch > 2 || val > 6 || *p == 0)
        {
            usb_CDC_send_text("#ERR,RANGE\n");
        }
        else if (scopesettings.waveviewmode)
        {
            //The menu does not allow it in waveform view mode either
            usb_CDC_send_text("#ERR,WAVEVIEW\n");
        }
        else
        {
            PCHANNELSETTINGS settings = (ch == 2) ? &scopesettings.channel2 : &scopesettings.channel1;
            settings->magnification = (uint8)val;
            scope_channel_settings(settings, 0);
            usb_CDC_send_text("#OK,SET\n");
        }

        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,INV,", 9) == 0)
    {
        //#SET,INV,ch,0|1: invert the channel on screen, as the channel menu does
        const char *p = &rx_buffer[9];
        uint32 ch  = usb_parse_uint(p);
        p = usb_skip_to_next_arg(p);
        uint32 val = usb_parse_uint(p);

        if (ch < 1 || ch > 2 || val > 1 || *p == 0)
        {
            usb_CDC_send_text("#ERR,RANGE\n");
        }
        else
        {
            PCHANNELSETTINGS settings = (ch == 2) ? &scopesettings.channel2 : &scopesettings.channel1;
            settings->invert = (uint8)val;
            scope_channel_settings(settings, 0);
            usb_CDC_send_text("#OK,SET\n");
        }

        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,CHEN,", 10) == 0)
    {
        const char *p = &rx_buffer[10];
        uint32 ch  = usb_parse_uint(p);
        p = usb_skip_to_next_arg(p);
        uint8 newval = (usb_parse_uint(p) != 0);

        PCHANNELSETTINGS settings = (ch == 2) ? &scopesettings.channel2 : &scopesettings.channel1;
        usb_set_channel_enable(settings, newval);
        usb_CDC_send_text("#OK,SET\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,TEDGE,", 11) == 0)
    {
        uint32 val = usb_parse_uint(&rx_buffer[11]);
        scopesettings.triggeredge = (val != 0);   //0-rising, 1-falling
        fpga_set_trigger_edge();
        usb_CDC_send_text("#OK,SET\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,TCH,", 9) == 0)
    {
        uint32 val = usb_parse_uint(&rx_buffer[9]);
        scopesettings.triggerchannel = (val != 0);   //0-CH1, 1-CH2
        fpga_set_trigger_channel();
        scope_calculate_trigger_vertical_position();
        usb_CDC_send_text("#OK,SET\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,TMODE,", 11) == 0)
    {
        uint32 val = usb_parse_uint(&rx_buffer[11]);
        if (val > 2) val = 2;   //0-auto, 1-single, 2-normal
        set_trigger_mode(val);
        usb_CDC_send_text("#OK,SET\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,TLEVEL,", 12) == 0)
    {
        //Not a voltage: this is the on screen pixel position of the trigger level
        //indicator (0..401), counted upwards from the bottom of the trace area (a
        //larger value moves the indicator up; seen on hardware: 213 is drawn at
        //screen y 236, 297 at y 152). fpga_set_trigger_level() derives the actual
        //ADC trigger level from this plus the trigger channel's volt/div setting.
        uint32 val = usb_parse_uint(&rx_buffer[12]);
        if (val > 401) val = 401;
        scopesettings.triggerverticalposition = (uint16)val;
        fpga_set_trigger_level();
        usb_CDC_send_text("#OK,SET\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SET,", 5) == 0)
    {
        usb_CDC_send_text("#ERR,UNKNOWN\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#STATE") == 0)
    {
        usb_CDC_send_text("#OK,RUN=");    usb_CDC_send_decimal(scopesettings.runstate);
        usb_CDC_send_text(",TIME=");      usb_CDC_send_decimal(scopesettings.timeperdiv);
        usb_CDC_send_text(",TMODE=");     usb_CDC_send_decimal(scopesettings.triggermode);
        usb_CDC_send_text(",TEDGE=");     usb_CDC_send_decimal(scopesettings.triggeredge);
        usb_CDC_send_text(",TCH=");       usb_CDC_send_decimal(scopesettings.triggerchannel);
        usb_CDC_send_text(",TLEVEL=");    usb_CDC_send_decimal(scopesettings.triggerverticalposition);
        usb_CDC_send_text(",CH1EN=");     usb_CDC_send_decimal(scopesettings.channel1.enable);
        usb_CDC_send_text(",CH1COUP=");   usb_CDC_send_decimal(scopesettings.channel1.coupling);
        usb_CDC_send_text(",CH1VDIV=");   usb_CDC_send_decimal(scopesettings.channel1.displayvoltperdiv);
        usb_CDC_send_text(",CH1PROBE=");  usb_CDC_send_decimal(scopesettings.channel1.magnification);
        usb_CDC_send_text(",CH1INV=");    usb_CDC_send_decimal(scopesettings.channel1.invert);
        usb_CDC_send_text(",CH2EN=");     usb_CDC_send_decimal(scopesettings.channel2.enable);
        usb_CDC_send_text(",CH2COUP=");   usb_CDC_send_decimal(scopesettings.channel2.coupling);
        usb_CDC_send_text(",CH2VDIV=");   usb_CDC_send_decimal(scopesettings.channel2.displayvoltperdiv);
        usb_CDC_send_text(",CH2PROBE=");  usb_CDC_send_decimal(scopesettings.channel2.magnification);
        usb_CDC_send_text(",CH2INV=");    usb_CDC_send_decimal(scopesettings.channel2.invert);
        usb_CDC_send_text("\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#WAVE") == 0)
    {
        //Captured waveform with everything needed to turn it into volts and seconds.
        //Reply: a header line "#OK,WAVE,NAME=value,...", then N raw sample bytes of
        //channel 1, N raw sample bytes of channel 2, then the line "#END".
        //  N        samples per channel
        //  FS       sample rate in samples per second (time step = 1 / FS)
        //  DIVHZ    1 / time per division, in Hz
        //  TRIGIDX  index of the sample at the trigger point, HAVETRIG 1 when triggered
        //  TRIGX    screen x position of the trigger point
        //  C1.. C2..  per channel fields, see usb_wave_channel_fields
        uint32 count = scopesettings.samplecount;

        if (count > MAX_SAMPLE_BUFFER_SIZE) count = MAX_SAMPLE_BUFFER_SIZE;

        usb_CDC_send_text("#OK,WAVE");
        usb_wave_field("N",        count);
        usb_wave_field("FS",       sample_rate[scopesettings.samplerate]);
        usb_wave_field("DIVHZ",    frequency_per_div[scopesettings.timeperdiv]);
        usb_wave_field("TIME",     scopesettings.timeperdiv);
        usb_wave_field("LONG",     scopesettings.long_mode);
        usb_wave_field("RUN",      scopesettings.runstate);
        usb_wave_field("TRIGIDX",  disp_trigger_index);
        usb_wave_field("HAVETRIG", disp_have_trigger);
        usb_wave_field("TRIGX",    scopesettings.triggerhorizontalposition);
        usb_wave_field("TCH",      scopesettings.triggerchannel);
        usb_wave_channel_fields("C1", &scopesettings.channel1);
        usb_wave_channel_fields("C2", &scopesettings.channel2);
        usb_CDC_send_text("\n");
        usb_CDC_in_ep_callback();

        usb_CDC_send_data(scopesettings.channel1.tracebuffer, count);
        usb_CDC_in_ep_callback();
        usb_CDC_send_data(scopesettings.channel2.tracebuffer, count);
        usb_CDC_in_ep_callback();

        usb_CDC_send_text("#END\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#IDN,RIGOL") == 0 || my_strcasecmp(rx_buffer, "#IDN,FNIRSI") == 0)
    {
        //What the SCPI *IDN? query answers until the next start (see scpi.h)
        scpi_set_rigol_identity(my_strcasecmp(rx_buffer, "#IDN,RIGOL") == 0);
        usb_CDC_send_text("#OK,IDN\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#TOUCH,", 7) == 0)
    {
        //#TOUCH,x,y[,ms]: touch the screen at pixel x,y for ms milliseconds
        //(default 100, at most 5000), then release. The reply is sent at once;
        //the firmware acts on the touch as it would on a finger.
        const char *p = &rx_buffer[7];
        uint32 x = usb_parse_uint(p);
        p = usb_skip_to_next_arg(p);
        uint32 y = usb_parse_uint(p);
        p = usb_skip_to_next_arg(p);
        uint32 ms = (*p) ? usb_parse_uint(p) : 100;

        if (x > 799 || y > 479)
        {
            usb_CDC_send_text("#ERR,RANGE\n");
            usb_CDC_in_ep_callback();
        }
        else
        {
            if (ms == 0)   ms = 100;
            if (ms > 5000) ms = 5000;

            tp_simulate_touch(x, y, ms);
            usb_CDC_send_text("#OK,TOUCH\n");
            usb_CDC_in_ep_callback();
        }
    }
    else if (my_strcasecmp(rx_buffer, "#SCREEN") == 0)
    {
        //Screenshot: one text header line, then the raw frame buffer the display
        //engine is showing (800 x 480 pixels, RGB565, little endian, row by row),
        //then the line "#END".
        //The transmit ring buffer is 32 KB and only drains when
        //usb_CDC_in_ep_callback() is called, so the image goes out in chunks
        //that are queued and flushed one at a time.
        const uint32 total = SCREEN_WIDTH * SCREEN_HEIGHT * 2;
        const uint32 chunk = 16384;
        uint8 *frame = (uint8 *)maindisplaybuffer;
        uint32 sent = 0;

        usb_CDC_send_text("#OK,SCREEN,800,480,RGB565,");
        usb_CDC_send_decimal(total);
        usb_CDC_send_text("\n");
        usb_CDC_in_ep_callback();

        while (sent < total)
        {
            uint32 n = total - sent;
            if (n > chunk) n = chunk;

            usb_CDC_send_data(&frame[sent], n);
            usb_CDC_in_ep_callback();
            sent += n;
        }

        //The image is a whole number of 512 byte packets, and the host driver
        //holds back the tail of such a transfer until a shorter packet arrives.
        //This closing line is that shorter packet, and marks the end for the host.
        usb_CDC_send_text("#END\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SDREAD,", 8) == 0)
    {
        //#SDREAD,sector: one sector of the SD card as 1024 hex digits. Read only.
        uint32 sector = usb_parse_uint(&rx_buffer[8]);

        if (sd_card_read(sector, 1, fw_verify) != SD_OK)
        {
            usb_CDC_send_text("#ERR,SD_READ\n");
        }
        else
        {
            usb_CDC_send_text("#OK,SDREAD,");
            usb_CDC_send_decimal(sector);
            usb_CDC_send_text(",");

            for (uint32 n = 0; n < 512; n++)
                send_hex_byte(fw_verify[n]);

            usb_CDC_send_text("\n");
        }

        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#FWBUF,", 7) == 0)
    {
        //#FWBUF,offset,hex: put bytes into the sector buffer at offset (0..511)
        const char *p = &rx_buffer[7];
        uint32 offset = usb_parse_uint(p);
        uint8  ok = 1;

        p = usb_skip_to_next_arg(p);

        while (*p && ok)
        {
            int32 high = usb_hex_digit(p[0]);
            int32 low  = (high >= 0) ? usb_hex_digit(p[1]) : -1;

            if (low < 0 || offset >= 512)
            {
                ok = 0;
            }
            else
            {
                fw_sector[offset++] = (uint8)((high << 4) | low);
                p += 2;
            }
        }

        usb_CDC_send_text(ok ? "#OK,FWBUF\n" : "#ERR,FWBUF\n");
        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#FWSECTOR,", 10) == 0)
    {
        //#FWSECTOR,index,adler32: write the sector buffer as sector "index" of the scope
        //program on the SD card (card sector 750 + index) and read it back. The
        //checksum (decimal) must be that of the 512 bytes in the buffer, so a
        //sector damaged or mixed up on the way is never written. Sector 0 holds
        //the header the boot loader looks for: it has to carry the eGON mark, or be
        //all zero (which makes the boot loader skip the program while it is replaced).
        const char *p = &rx_buffer[10];
        uint32 index = usb_parse_uint(p);
        p = usb_skip_to_next_arg(p);
        uint32 checksum = usb_parse_uint(p);
        uint8  header_ok = 1;

        if (index == 0 && memcmp(&fw_sector[4], "eGON.EXE", 8) != 0)
        {
            for (uint32 n = 0; n < 512; n++)
                if (fw_sector[n]) header_ok = 0;
        }

        if (index >= SCOPE_PROGRAM_MAX_SECTORS || *p == 0)
        {
            usb_CDC_send_text("#ERR,RANGE\n");
        }
        else if (checksum != usb_adler32(fw_sector, 512))
        {
            usb_CDC_send_text("#ERR,CHECKSUM\n");
        }
        else if (!header_ok)
        {
            usb_CDC_send_text("#ERR,HEADER\n");
        }
        else if (sd_card_write(SCOPE_PROGRAM_START_SECTOR + index, 1, fw_sector) != SD_OK)
        {
            usb_CDC_send_text("#ERR,SD_WRITE\n");
        }
        else if (sd_card_read(SCOPE_PROGRAM_START_SECTOR + index, 1, fw_verify) != SD_OK)
        {
            usb_CDC_send_text("#ERR,SD_READ\n");
        }
        else if (memcmp(fw_sector, fw_verify, 512) != 0)
        {
            usb_CDC_send_text("#ERR,VERIFY\n");
        }
        else
        {
            usb_CDC_send_text("#OK,FWSECTOR,");
            usb_CDC_send_decimal(index);
            usb_CDC_send_text("\n");
        }

        usb_CDC_in_ep_callback();
    }
    else if (strncmp(rx_buffer, "#SDWRITE,", 9) == 0)
    {
        //#SDWRITE,sector,adler32: write the sector buffer to a card sector of the
        //firmware area and read it back. Same checks as "#FWSECTOR"; the sectors
        //where the boot loader, the updater and the scope program start must get
        //a program header or zeros.
        const char *p = &rx_buffer[9];
        uint32 sector = usb_parse_uint(p);
        p = usb_skip_to_next_arg(p);
        uint32 checksum = usb_parse_uint(p);
        uint8  is_start = (sector == BOOT_LOADER_START_SECTOR || sector == UPDATER_START_SECTOR || sector == SCOPE_PROGRAM_START_SECTOR);

        if (!usb_firmware_sector_allowed(sector) || *p == 0)
        {
            usb_CDC_send_text("#ERR,RANGE\n");
        }
        else if (checksum != usb_adler32(fw_sector, 512))
        {
            usb_CDC_send_text("#ERR,CHECKSUM\n");
        }
        else if (is_start && !usb_sector_buffer_is_header(fw_sector))
        {
            usb_CDC_send_text("#ERR,HEADER\n");
        }
        else if (sd_card_write(sector, 1, fw_sector) != SD_OK)
        {
            usb_CDC_send_text("#ERR,SD_WRITE\n");
        }
        else if (sd_card_read(sector, 1, fw_verify) != SD_OK)
        {
            usb_CDC_send_text("#ERR,SD_READ\n");
        }
        else if (memcmp(fw_sector, fw_verify, 512) != 0)
        {
            usb_CDC_send_text("#ERR,VERIFY\n");
        }
        else
        {
            usb_CDC_send_text("#OK,SDWRITE,");
            usb_CDC_send_decimal(sector);
            usb_CDC_send_text("\n");
        }

        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#TXSTAT") == 0)
    {
        //Diagnostics: bytes of replies that were dropped since the start because the PC did not read them
        usb_CDC_send_text("#OK,TXSTAT,DROPPED=");
        usb_CDC_send_decimal(usb_cdc_tx_dropped);
        usb_CDC_send_text("\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#ACQSTAT") == 0)
    {
        //Diagnostics: the FPGA kind (1 is the original FNIRSI one) and the record length values
        usb_CDC_send_text("#OK,ACQSTAT,FPGA=");
        usb_CDC_send_decimal(fpgasettings.fw_FPGA);
        usb_CDC_send_text(",MAX=");
        usb_CDC_send_decimal(fpga_max_samples());
        usb_CDC_send_text(",TOTAL=");
        usb_CDC_send_decimal(fpgasettings.totalsamples);
        usb_CDC_send_text(",COUNT=");
        usb_CDC_send_decimal(scopesettings.samplecount);
        usb_CDC_send_text(",NOF=");
        usb_CDC_send_decimal(scopesettings.nofsamples);
        usb_CDC_send_text(",ROLL=");
        usb_CDC_send_decimal(scopesettings.long_mode);
        usb_CDC_send_text(",VIEW=");
        usb_CDC_send_decimal(scopesettings.waveviewmode);
        usb_CDC_send_text(",AVG=");
        usb_CDC_send_decimal(scopesettings.average_mode);
        usb_CDC_send_text("\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#SAVE") == 0)
    {
        //Save the current settings to the SD card, as switching the scope off does.
        //In a development build this includes USB serial mode being on.
        scope_save_configuration_data();
        usb_CDC_send_text("#OK,SAVE\n");
        usb_CDC_in_ep_callback();
    }
    else if (my_strcasecmp(rx_buffer, "#RESET") == 0)
    {
        //Restart the scope: the boot loader starts whatever the SD card holds
        usb_CDC_send_text("#OK,RESET\n");
        usb_CDC_in_ep_callback();
        timer0_delay(100);
        watchdog_reset_now();
    }
    else if (my_strcasecmp(rx_buffer, "#FEL") == 0)
    {
        //Request FEL mode (no on screen boot menu) on the next boot, through the
        //same SD sector the boot menu setting uses, so the bootloader picks it
        //up without any touch input.
        //The sector is read from the card first: the RAM copy at 0x81BFFC00 is
        //only filled by the bootloader, so in a build that was itself loaded
        //over FEL it holds garbage, and writing it back would destroy the
        //display configuration stored in the same sector.
        //The boot choice is a single byte at offset 0x1F, which is how the
        //bootloader reads it, so it is written as a byte here too.
        uint8 *config = (uint8 *)0x81BFFC00;

        if (sd_card_read(DISPLAY_CONFIG_SECTOR, 1, config) != SD_OK)
        {
            usb_CDC_send_text("#ERR,SD_READ\n");
            usb_CDC_in_ep_callback();
        }
        else
        {
            config[0x1F] = 2;

            if (sd_card_write(DISPLAY_CONFIG_SECTOR, 1, config) != SD_OK)
            {
                usb_CDC_send_text("#ERR,SD_WRITE\n");
                usb_CDC_in_ep_callback();
            }
            else
            {
                //Acknowledge the command before the USB connection drops
                usb_CDC_send_text("#OK,FEL\n");
                usb_CDC_in_ep_callback();

                //Give the USB transfer time to actually leave before the reset
                timer0_delay(100);

                watchdog_reset_now();
            }
        }
    }
    else
    {
        usb_CDC_send_text("#ERR,UNKNOWN\n");
        usb_CDC_in_ep_callback();
    }
}

//----------------------------------------------------------------------------------------------------------------------------------
