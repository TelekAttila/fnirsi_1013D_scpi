//----------------------------------------------------------------------------------------------------------------------------------
// SCPI command interpreter for the USB serial port.
//
// The command set is a subset of the Rigol DS1000Z programming manual, so that PC software
// and scripts written for common bench scopes need little or no change. Every line that does
// not start with '#' is handled here (the '#' commands are in remote.c).
//
// Supported (short or long form, any case, several commands on a line separated by ';',
// each one written with its full path):
//   *IDN?  *OPC?  *CLS  *ESR?  *STB?  :SYSTem:ERRor?
//   :RUN  :STOP  :SINGle
//   :CHANnel<n>:DISPlay  :COUPling  :SCALe  :PROBe  :INVert          (set and query)
//   :TIMebase:SCALe  :TIMebase:MAIN:SCALe                            (set and query)
//   :ACQuire:SRATe?  :ACQuire:MDEPth  :ACQuire:TYPE  :ACQuire:AVERages  (set and query)
//   :MEASure:ITEM? <item>[,<source>]  and  :MEASure:<item>? [<source>]
//       items: VMAX VMIN VPP VAVG VRMS FREQuency PERiod PWIDth NWIDth PDUTy NDUTy
//   :TRIGger:MODE?  :TRIGger:STATus?  :TRIGger:SWEep
//   :TRIGger:EDGe:SOURce  :SLOPe  :LEVel                             (set and query)
//   :WAVeform:SOURce  :MODE  :FORMat  :POINts?  :PREamble?  :DATA?  :STARt  :STOP
//       MODE NORMal (default): up to 1200 samples starting at the left edge of the screen
//       MODE RAW: the whole capture buffer
//   :WAVeform:XINCrement?  :XORigin?  :XREFerence?  :YINCrement?  :YORigin?  :YREFerence?
//   :DISPlay:DATA?                                 (screenshot: a .bmp file as a binary block)
//
// A command that sets something sends no reply. Errors are kept for :SYSTem:ERRor?.
//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"
#include "variables.h"
#include "cdc_class.h"
#include "fpga_control.h"
#include "scope_functions.h"
#include "statemachine.h"
#include "menu.h"
#include "test.h"
#include "scpi.h"

//----------------------------------------------------------------------------------------------------------------------------------
//Provided by remote.c and usb_interface.c

void  usb_CDC_send_data(uint8 *data, uint32 length);
uint8 usb_set_run_state(uint8 run);
void  usb_set_channel_enable(PCHANNELSETTINGS settings, uint8 enable);
uint8 usb_set_time_base(uint32 index);
void  set_trigger_mode(uint32 mode);

//----------------------------------------------------------------------------------------------------------------------------------

#define SCPI_ERR_NONE               0
#define SCPI_ERR_MISSING_PARAM   -109
#define SCPI_ERR_UNDEFINED_HDR   -113
#define SCPI_ERR_SETTINGS        -221
#define SCPI_ERR_OUT_OF_RANGE    -222
#define SCPI_ERR_ILLEGAL_VALUE   -224

//Only the first error since the last :SYSTem:ERRor? or *CLS is kept
static int32 scpi_error = SCPI_ERR_NONE;

//1 while the scope presents itself as a Rigol DS1052E (see scpi.h)
static uint8 scpi_rigol_identity = 0;

//Points and vertical steps per division of a DS1052E waveform (:WAVeform:DATA? as a Rigol)
#define SCPI_RIGOL_POINTS          600
#define SCPI_RIGOL_STEPS_PER_DIV   25.6

//:WAVeform:MODE: 0 NORMal (the part on screen), 1 RAW (the whole capture buffer)
static uint8 scpi_wave_raw = 0;

//:WAVeform:STARt and :STOP, first and last point :WAVeform:DATA? sends, counted from 1 within
//the points of the mode. Stop 0 stands for the last point.
static uint32 scpi_wave_start = 1;
static uint32 scpi_wave_stop  = 0;

//volts = (sample - YORigin - YREFerence) * YINCrement
#define SCPI_WAVE_YREFERENCE   128

//Points of a NORMal mode waveform, as on the Rigol scopes this command set comes from
#define SCPI_NORMAL_POINTS   1200

//Channel :WAVeform:DATA? and :WAVeform:PREamble? refer to (1 or 2)
static uint8 scpi_wave_source = 1;

//First and last time per div index reachable over SCPI (the short time base, 200ms/div .. 5ns/div)
#define SCPI_TIME_FIRST   11
#define SCPI_TIME_LAST    34

//Screen pixels per division
#define PIXELS_PER_DIV    50

//Probe factors in the order of the channel menu (settings->magnification)
static const double probe_factors[7] = { 0.5, 1.0, 10.0, 20.0, 50.0, 100.0, 1000.0 };

//----------------------------------------------------------------------------------------------------------------------------------
//Text helpers (there is no C library in this firmware)

static char scpi_upper(char c)
{
  return ((c >= 'a') && (c <= 'z')) ? (char)(c - 32) : c;
}

static uint8 scpi_is_keyword_char(char c)
{
  c = scpi_upper(c);
  return ((c >= 'A') && (c <= 'Z')) || (c == '*');
}

static uint8 scpi_is_digit(char c)
{
  return (c >= '0') && (c <= '9');
}

static void scpi_set_error(int32 error)
{
  if(scpi_error == SCPI_ERR_NONE)
  {
    scpi_error = error;
  }
}

static void scpi_reply(const char *text)
{
  usb_CDC_send_text(text);
  usb_CDC_send_text("\n");
  usb_CDC_in_ep_callback();
}

//Put an unsigned number into the buffer, returns the position after it
static char *scpi_put_uint(char *buffer, uint32 value, uint32 mindigits)
{
  char   digits[10];
  uint32 count = 0;

  do
  {
    digits[count++] = (char)('0' + (value % 10));
    value /= 10;
  } while(value);

  while(mindigits > count)
  {
    *buffer++ = '0';
    mindigits--;
  }

  while(count)
  {
    *buffer++ = digits[--count];
  }

  return(buffer);
}

static char *scpi_put_int(char *buffer, int32 value)
{
  if(value < 0)
  {
    *buffer++ = '-';
    value = -value;
  }

  return(scpi_put_uint(buffer, (uint32)value, 1));
}

//Put a number in the form 1.234567e-03 into the buffer, returns the position after it
static char *scpi_put_float(char *buffer, double value)
{
  int32  exponent = 0;
  uint32 mantissa;

  if(value < 0)
  {
    *buffer++ = '-';
    value = -value;
  }

  if(value > 0)
  {
    while(value >= 10.0) { value /= 10.0; exponent++; }
    while(value <  1.0)  { value *= 10.0; exponent--; }
  }

  //Seven significant digits, rounded
  mantissa = (uint32)((value * 1000000.0) + 0.5);

  if(mantissa >= 10000000)
  {
    mantissa /= 10;
    exponent++;
  }

  *buffer++ = (char)('0' + (mantissa / 1000000));
  *buffer++ = '.';
  buffer = scpi_put_uint(buffer, mantissa % 1000000, 6);
  *buffer++ = 'e';

  if(exponent < 0)
  {
    *buffer++ = '-';
    exponent = -exponent;
  }
  else
  {
    *buffer++ = '+';
  }

  return(scpi_put_uint(buffer, (uint32)exponent, 2));
}

static void scpi_reply_float(double value)
{
  char text[24];

  *scpi_put_float(text, value) = 0;
  scpi_reply(text);
}

static void scpi_reply_int(int32 value)
{
  char text[16];

  *scpi_put_int(text, value) = 0;
  scpi_reply(text);
}

//Read a number like -1.5, 2e-3 or 500m is not supported: plain and exponent notation only.
//Returns 0 when the text does not start with a number.
static uint8 scpi_parse_float(const char *text, double *result)
{
  double value    = 0.0;
  double scale    = 1.0;
  int32  exponent = 0;
  uint8  negative = 0;
  uint8  expneg   = 0;
  uint8  digits   = 0;

  if(*text == '-') { negative = 1; text++; }
  else if(*text == '+') { text++; }

  while(scpi_is_digit(*text))
  {
    value = (value * 10.0) + (*text++ - '0');
    digits = 1;
  }

  if(*text == '.')
  {
    text++;

    while(scpi_is_digit(*text))
    {
      scale /= 10.0;
      value += (*text++ - '0') * scale;
      digits = 1;
    }
  }

  if(!digits)
  {
    return(0);
  }

  if((*text == 'e') || (*text == 'E'))
  {
    text++;

    if(*text == '-') { expneg = 1; text++; }
    else if(*text == '+') { text++; }

    while(scpi_is_digit(*text))
    {
      exponent = (exponent * 10) + (*text++ - '0');

      if(exponent > 40) exponent = 40;
    }

    while(exponent--)
    {
      if(expneg) value /= 10.0; else value *= 10.0;
    }
  }

  *result = negative ? -value : value;

  return(1);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Keyword matching. In a pattern like "CHANnel" the capitals are the short form; the text has
//to be exactly the short form or the whole word. Returns the number of characters matched, 0 for none.

static uint32 scpi_match_word(const char *text, const char *pattern)
{
  uint32 shortlen = 0;
  uint32 longlen  = 0;
  uint32 textlen  = 0;
  uint32 i;

  while(scpi_is_keyword_char(pattern[longlen]))
  {
    if((pattern[longlen] < 'a') || (pattern[longlen] > 'z'))
    {
      shortlen = longlen + 1;
    }

    longlen++;
  }

  while(scpi_is_keyword_char(text[textlen]))
  {
    textlen++;
  }

  if((textlen != shortlen) && (textlen != longlen))
  {
    return(0);
  }

  for(i=0;i<textlen;i++)
  {
    if(scpi_upper(text[i]) != scpi_upper(pattern[i]))
    {
      return(0);
    }
  }

  return(textlen);
}

//Match a whole command header against a pattern like "CHANnel#:SCALe", where # stands for an
//optional number (1 when left out). Returns the position after the header, or 0 for no match.
static const char *scpi_match_header(const char *text, const char *pattern, uint32 *suffix)
{
  uint32 length;

  *suffix = 1;

  while(1)
  {
    length = scpi_match_word(text, pattern);

    if(length == 0)
    {
      return(0);
    }

    text += length;

    while(scpi_is_keyword_char(*pattern))
    {
      pattern++;
    }

    if(*pattern == '#')
    {
      pattern++;

      if(scpi_is_digit(*text))
      {
        *suffix = 0;

        while(scpi_is_digit(*text))
        {
          *suffix = (*suffix * 10) + (uint32)(*text++ - '0');
        }
      }
    }

    if(*pattern == 0)
    {
      //The header has to end here too
      if((*text == 0) || (*text == '?') || (*text == ' ') || (*text == '\t'))
      {
        return(text);
      }

      return(0);
    }

    //The pattern continues with the next level, so the text has to as well
    if(*text != ':')
    {
      return(0);
    }

    pattern++;
    text++;
  }
}

//Is the parameter this word (short or long form) and nothing else
static uint8 scpi_arg_is(const char *arg, const char *pattern)
{
  uint32 length = scpi_match_word(arg, pattern);

  if(length == 0)
  {
    return(0);
  }

  //Allow a trailing number as part of the word (CHAN1, CHANnel2), compared literally
  arg     += length;
  pattern += length;

  while(scpi_is_keyword_char(*pattern))
  {
    pattern++;
  }

  while(*pattern && (*pattern == *arg))
  {
    pattern++;
    arg++;
  }

  return((*pattern == 0) && ((*arg == 0) || (*arg == ' ')));
}

//ON, OFF, 1 or 0. Returns 0 when the parameter is none of these.
static uint8 scpi_parse_bool(const char *arg, uint8 *value)
{
  if(scpi_arg_is(arg, "ON") || ((arg[0] == '1') && (arg[1] == 0)))
  {
    *value = 1;
    return(1);
  }

  if(scpi_arg_is(arg, "OFF") || ((arg[0] == '0') && (arg[1] == 0)))
  {
    *value = 0;
    return(1);
  }

  return(0);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Conversions between the firmware's settings and physical units

static PCHANNELSETTINGS scpi_channel(uint32 number)
{
  return((number == 2) ? &scopesettings.channel2 : &scopesettings.channel1);
}

static double scpi_power_of_1000(int32 power)
{
  double value = 1.0;

  while(power > 0) { value *= 1000.0; power--; }
  while(power < 0) { value /= 1000.0; power++; }

  return(value);
}

//Volts per screen pixel for a probe factor and volt per div index, from the same table the
//firmware uses for its on screen measurements (scope_display_voltage)
static double scpi_volts_per_pixel(uint32 magnification, uint32 voltperdiv)
{
  const VOLTCALCDATA *vcd = &volt_calc_data[magnification][voltperdiv];

  return((double)vcd->mul_factor * 0.01 * scpi_power_of_1000((int32)vcd->volt_scale - 4));
}

static double scpi_volts_per_div(PCHANNELSETTINGS settings, uint32 voltperdiv)
{
  return(scpi_volts_per_pixel(settings->magnification, voltperdiv) * PIXELS_PER_DIV);
}

//Volts per raw sample step, the linear form of the firmware's integer calculation
static double scpi_volts_per_sample(PCHANNELSETTINGS settings)
{
  double value = (double)settings->input_calibration[settings->samplevoltperdiv] / 2097152.0;   // >> VOLTAGE_SHIFTER

  if(settings->displayvoltperdiv != settings->samplevoltperdiv)
  {
    value = (value * vertical_scaling_factors[settings->displayvoltperdiv][settings->samplevoltperdiv]) / 10000.0;
  }

  return(value * scpi_volts_per_pixel(settings->magnification, settings->displayvoltperdiv));
}

//What the firmware adds to a raw sample before it takes off the 128 center (fpga_read_sample_data)
static int32 scpi_sample_dc_shift(PCHANNELSETTINGS settings)
{
  if(settings->dc_shift_value == 0)
  {
    return(0);
  }

  return((settings->dcoffset * 100) / settings->dc_shift_value);
}

//Seconds per division of a time per div index, read from the text the scope shows for it ("5ms/div")
static double scpi_seconds_per_div(uint32 index)
{
  const char *text  = (const char *)time_div_texts[index];
  double      value = 0.0;

  while(scpi_is_digit(*text))
  {
    value = (value * 10.0) + (*text++ - '0');
  }

  if(*text == 'm') return(value / 1000.0);
  if(*text == 'u') return(value / 1000000.0);
  if(*text == 'n') return(value / 1000000000.0);

  return(value);
}

static double scpi_sample_rate(void)
{
  return((double)sample_rate[scopesettings.samplerate]);
}

static uint32 scpi_sample_count(void)
{
  uint32 count = scopesettings.samplecount;

  return((count > MAX_SAMPLE_BUFFER_SIZE) ? MAX_SAMPLE_BUFFER_SIZE : count);
}

//The part of the capture buffer the waveform commands work on in the current mode
static void scpi_wave_window(uint32 *first, uint32 *count)
{
  uint32 total = scpi_sample_count();
  double pixelspersample;
  int32  start;

  *first = 0;
  *count = total;

  if(scpi_wave_raw || (total <= SCPI_NORMAL_POINTS))
  {
    return;
  }

  //Same relation between samples and screen x positions as scope_display_trace_data uses: the
  //trigger sample is drawn at triggerhorizontalposition, the trace area starts at x position 3
  pixelspersample = ((double)PIXELS_PER_DIV * frequency_per_div[scopesettings.timeperdiv]) / sample_rate[scopesettings.samplerate];

  start = (int32)disp_trigger_index - (int32)((scopesettings.triggerhorizontalposition - 3) / pixelspersample);

  if(start < 0)
  {
    start = 0;
  }

  if(start > (int32)(total - SCPI_NORMAL_POINTS))
  {
    start = (int32)(total - SCPI_NORMAL_POINTS);
  }

  *first = (uint32)start;
  *count = SCPI_NORMAL_POINTS;
}

static double scpi_abs(double value)
{
  return((value < 0) ? -value : value);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Command handlers. suffix is the number in the header (channel), query is 1 for a "?" command.

typedef void (*SCPIHANDLER)(uint32 suffix, uint8 query, const char *arg);

static void scpi_idn(uint32 suffix, uint8 query, const char *arg)
{
  if(query) scpi_reply(scpi_rigol_identity ? "RIGOL TECHNOLOGIES,DS1052E,DS1ET000000001,00.04.02.01.00" : "FNIRSI,1013D,0," VERSION_STRING_FULL);
    else scpi_set_error(SCPI_ERR_UNDEFINED_HDR);
}

static void scpi_opc(uint32 suffix, uint8 query, const char *arg)
{
  //Every command is finished before the next one is read
  if(query) scpi_reply("1");
}

static void scpi_cls(uint32 suffix, uint8 query, const char *arg)
{
  scpi_error = SCPI_ERR_NONE;
}

static void scpi_zero(uint32 suffix, uint8 query, const char *arg)
{
  if(query) scpi_reply("0");
}

static void scpi_system_error(uint32 suffix, uint8 query, const char *arg)
{
  switch(scpi_error)
  {
    case SCPI_ERR_NONE:           scpi_reply("0,\"No error\"");                   break;
    case SCPI_ERR_MISSING_PARAM:  scpi_reply("-109,\"Missing parameter\"");       break;
    case SCPI_ERR_UNDEFINED_HDR:  scpi_reply("-113,\"Undefined header\"");        break;
    case SCPI_ERR_SETTINGS:       scpi_reply("-221,\"Settings conflict\"");       break;
    case SCPI_ERR_OUT_OF_RANGE:   scpi_reply("-222,\"Data out of range\"");       break;
    default:                      scpi_reply("-224,\"Illegal parameter value\""); break;
  }

  scpi_error = SCPI_ERR_NONE;
}

static void scpi_run(uint32 suffix, uint8 query, const char *arg)
{
  if(!usb_set_run_state(1)) scpi_set_error(SCPI_ERR_SETTINGS);
}

static void scpi_stop(uint32 suffix, uint8 query, const char *arg)
{
  if(!usb_set_run_state(0)) scpi_set_error(SCPI_ERR_SETTINGS);
}

static void scpi_single(uint32 suffix, uint8 query, const char *arg)
{
  set_trigger_mode(1);
}

//A channel number other than 1 or 2 is an error; returns 0 then
static uint8 scpi_check_channel(uint32 suffix)
{
  if((suffix < 1) || (suffix > 2))
  {
    scpi_set_error(SCPI_ERR_UNDEFINED_HDR);
    return(0);
  }

  return(1);
}

static void scpi_channel_display(uint32 suffix, uint8 query, const char *arg)
{
  uint8 value;

  if(!scpi_check_channel(suffix)) return;

  if(query) scpi_reply_int(scpi_channel(suffix)->enable);
  else if(scpi_parse_bool(arg, &value)) usb_set_channel_enable(scpi_channel(suffix), value);
  else scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
}

static void scpi_channel_coupling(uint32 suffix, uint8 query, const char *arg)
{
  PCHANNELSETTINGS settings = scpi_channel(suffix);

  if(!scpi_check_channel(suffix)) return;

  if(query)
  {
    scpi_reply(settings->coupling ? "AC" : "DC");
  }
  else if(scpi_arg_is(arg, "AC") || scpi_arg_is(arg, "DC"))
  {
    settings->coupling = scpi_arg_is(arg, "AC");   //0-DC, 1-AC
    fpga_set_channel_coupling(settings);
    fpga_set_channel_offset(settings);
    scope_channel_settings(settings, 0);
  }
  else
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
  }
}

static void scpi_channel_scale(uint32 suffix, uint8 query, const char *arg)
{
  PCHANNELSETTINGS settings = scpi_channel(suffix);
  double value;
  double difference;
  double best = 0.0;
  uint32 index;
  uint32 bestindex = 0;

  if(!scpi_check_channel(suffix)) return;

  if(query)
  {
    scpi_reply_float(scpi_volts_per_div(settings, settings->displayvoltperdiv));
  }
  else if(!scpi_parse_float(arg, &value) || (value <= 0))
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
  }
  else
  {
    //Take the setting nearest to the requested volts per division
    for(index=0;index<7;index++)
    {
      difference = scpi_abs(scpi_volts_per_div(settings, index) - value);

      if((index == 0) || (difference < best))
      {
        best      = difference;
        bestindex = index;
      }
    }

    settings->displayvoltperdiv = (uint8)bestindex;
    match_volt_per_div_settings(settings);
    scope_channel_settings(settings, 0);
  }
}

static void scpi_channel_probe(uint32 suffix, uint8 query, const char *arg)
{
  PCHANNELSETTINGS settings = scpi_channel(suffix);
  double value;
  uint32 index;

  if(!scpi_check_channel(suffix)) return;

  if(query)
  {
    scpi_reply_float(probe_factors[settings->magnification]);
  }
  else if(!scpi_parse_float(arg, &value))
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
  }
  else if(scopesettings.waveviewmode)
  {
    //The channel menu does not allow it in waveform view mode either
    scpi_set_error(SCPI_ERR_SETTINGS);
  }
  else
  {
    for(index=0;index<7;index++)
    {
      if(scpi_abs(probe_factors[index] - value) < (probe_factors[index] * 0.01))
      {
        settings->magnification = (uint8)index;
        scope_channel_settings(settings, 0);
        return;
      }
    }

    scpi_set_error(SCPI_ERR_OUT_OF_RANGE);
  }
}

static void scpi_channel_invert(uint32 suffix, uint8 query, const char *arg)
{
  PCHANNELSETTINGS settings = scpi_channel(suffix);
  uint8 value;

  if(!scpi_check_channel(suffix)) return;

  if(query)
  {
    scpi_reply_int(settings->invert);
  }
  else if(scpi_parse_bool(arg, &value))
  {
    settings->invert = value;
    scope_channel_settings(settings, 0);
  }
  else
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
  }
}

//The zero volt line is taken to be at the trace position (see scpi_trigger_level); the offset
//is its distance from the middle of the screen (position 200), up is positive.
static double scpi_channel_offset_volts(PCHANNELSETTINGS settings)
{
  return(((int32)settings->traceposition - 200) * scpi_volts_per_pixel(settings->magnification, settings->displayvoltperdiv));
}

static void scpi_channel_offset(uint32 suffix, uint8 query, const char *arg)
{
  //Query only
  if(!scpi_check_channel(suffix)) return;

  if(query) scpi_reply_float(scpi_channel_offset_volts(scpi_channel(suffix)));
    else scpi_set_error(SCPI_ERR_SETTINGS);
}

static void scpi_timebase_offset(uint32 suffix, uint8 query, const char *arg)
{
  //Query only: time of the middle of the NORMal mode waveform relative to the trigger point
  uint32 first;
  uint32 count;

  if(query)
  {
    scpi_wave_window(&first, &count);
    scpi_reply_float(((double)first + (count / 2.0) - (double)disp_trigger_index) / scpi_sample_rate());
  }
  else
  {
    scpi_set_error(SCPI_ERR_SETTINGS);
  }
}

static void scpi_timebase_scale(uint32 suffix, uint8 query, const char *arg)
{
  double value;
  double ratio;
  double best = 0.0;
  uint32 index;
  uint32 bestindex = SCPI_TIME_FIRST;

  if(query)
  {
    scpi_reply_float(scpi_seconds_per_div(scopesettings.timeperdiv));
  }
  else if(!scpi_parse_float(arg, &value) || (value <= 0))
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
  }
  else
  {
    //Take the nearest setting, compared as a ratio because the steps are 1-2-5
    for(index=SCPI_TIME_FIRST;index<=SCPI_TIME_LAST;index++)
    {
      ratio = scpi_seconds_per_div(index) / value;

      if(ratio < 1.0) ratio = 1.0 / ratio;

      if((index == SCPI_TIME_FIRST) || (ratio < best))
      {
        best      = ratio;
        bestindex = index;
      }
    }

    if(!usb_set_time_base(bestindex)) scpi_set_error(SCPI_ERR_SETTINGS);
  }
}

static void scpi_acquire_srate(uint32 suffix, uint8 query, const char *arg)
{
  if(query) scpi_reply_float(scpi_sample_rate());
}

//Record length per channel. The choices are those of the ACQ menu (3000, 6000, 9000, 12000 and 15000 or 16000);
//which of them exist depends on the FPGA, the original FNIRSI one holds 3000 only.
static void scpi_acquire_mdepth(uint32 suffix, uint8 query, const char *arg)
{
  double value;
  uint32 index;

  if(query)
  {
    scpi_reply_int((int32)scpi_sample_count());
    return;
  }

  if(!scpi_parse_float(arg, &value))
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
    return;
  }

  for(index=0;index<5;index++)
  {
    if((double)fpga_memory_choice(index) == value) break;
  }

  if((index == 5) || (fpga_memory_choice(index) > fpga_max_samples()))
  {
    scpi_set_error(SCPI_ERR_OUT_OF_RANGE);
    return;
  }

  //The menu does not change it in the waveform viewer, and in roll mode it means something else
  if(scopesettings.waveviewmode || scopesettings.long_mode)
  {
    scpi_set_error(SCPI_ERR_SETTINGS);
    return;
  }

  //As the touch on the Memory column of the ACQ menu
  scopesettings.samplecount = fpga_memory_choice(index);
  fpgasettings.totalsamples = scopesettings.samplecount;
  calculate_trigger_position_mem();
  scope_acqusition_settings(0);
}

//Averaging: the firmware's average_mode is 0 off, 1..4 for 2, 4, 8 and 16 records
static uint8 scpi_average_index = 1;

static void scpi_set_average_mode(uint8 mode)
{
  //No averaging in roll mode, as in the ACQ menu
  if(scopesettings.long_mode)
  {
    scpi_set_error(SCPI_ERR_SETTINGS);
    return;
  }

  scopesettings.average_mode = mode;
  scope_acqusition_settings(0);
}

static void scpi_acquire_type(uint32 suffix, uint8 query, const char *arg)
{
  if(query) scpi_reply(scopesettings.average_mode ? "AVER" : "NORM");
  else if(scpi_arg_is(arg, "NORMal"))   scpi_set_average_mode(0);
  else if(scpi_arg_is(arg, "AVERages")) scpi_set_average_mode(scpi_average_index);
  else scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
}

static void scpi_acquire_averages(uint32 suffix, uint8 query, const char *arg)
{
  double value;
  uint8  index;

  //While averaging is on the count in use is the one to report
  if(scopesettings.average_mode && (scopesettings.average_mode < AVERAGE_MODES)) scpi_average_index = scopesettings.average_mode;

  if(query)
  {
    scpi_reply_int(1 << scpi_average_index);
    return;
  }

  if(!scpi_parse_float(arg, &value))
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
    return;
  }

  for(index=1;index<AVERAGE_MODES;index++)
  {
    if((double)(1 << index) == value) break;
  }

  if(index == AVERAGE_MODES)
  {
    scpi_set_error(SCPI_ERR_OUT_OF_RANGE);
    return;
  }

  scpi_average_index = index;

  //Takes effect at once when averaging is on, else with :ACQuire:TYPE AVERages
  if(scopesettings.average_mode) scpi_set_average_mode(index);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Measurements. The values are the ones the scope shows in its measurement tiles: the firmware's own
//functions make the text, and the number behind that text is taken before it is cut to three digits.

#define SCPI_MEASURE_INVALID   "9.9E37"      //What Rigol scopes answer when there is nothing to measure

#define SCPI_MEAS_VMAX      0
#define SCPI_MEAS_VMIN      1
#define SCPI_MEAS_VPP       2
#define SCPI_MEAS_VAVG      3
#define SCPI_MEAS_VRMS      4
#define SCPI_MEAS_FREQ      5
#define SCPI_MEAS_PERIOD    6
#define SCPI_MEAS_PWIDTH    7
#define SCPI_MEAS_NWIDTH    8
#define SCPI_MEAS_PDUTY     9
#define SCPI_MEAS_NDUTY    10
#define SCPI_MEAS_COUNT    11

static const char *scpi_measure_items[SCPI_MEAS_COUNT] =
{
  "VMAX", "VMIN", "VPP", "VAVG", "VRMS", "FREQuency", "PERiod", "PWIDth", "NWIDth", "PDUTy", "NDUTy"
};

static void scpi_measure(uint32 item, const char *source)
{
  PCHANNELSETTINGS settings;

  while(*source == ' ') source++;

  //Without a source the one of :WAVeform:SOURce
  if(*source == 0)                          settings = scpi_channel(scpi_wave_source);
  else if(scpi_arg_is(source, "CHANnel1"))  settings = &scopesettings.channel1;
  else if(scpi_arg_is(source, "CHANnel2"))  settings = &scopesettings.channel2;
  else
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
    scpi_reply(SCPI_MEASURE_INVALID);
    return;
  }

  //Nothing to measure on a channel that is off. In roll mode the tiles are filled by another part
  //of the firmware, in other units; not supported here.
  if(!settings->enable || scopesettings.long_mode)
  {
    if(scopesettings.long_mode) scpi_set_error(SCPI_ERR_SETTINGS);
    scpi_reply(SCPI_MEASURE_INVALID);
    return;
  }

  //The duty cycles are a ratio of two times; the firmware shows them in percent with one decimal
  if((item == SCPI_MEAS_PDUTY) || (item == SCPI_MEAS_NDUTY))
  {
    if(!settings->frequencyvalid || !settings->periodtime)
    {
      scpi_reply(SCPI_MEASURE_INVALID);
      return;
    }

    scpi_reply_float((double)((item == SCPI_MEAS_PDUTY) ? settings->hightime : settings->lowtime) / (double)settings->periodtime);
    return;
  }

  switch(item)
  {
    case SCPI_MEAS_VMAX:   scope_display_vmax(settings);      break;
    case SCPI_MEAS_VMIN:   scope_display_vmin(settings);      break;
    case SCPI_MEAS_VPP:    scope_display_vpp(settings);       break;
    case SCPI_MEAS_VAVG:   scope_display_vavg(settings);      break;
    case SCPI_MEAS_VRMS:   scope_display_vrms(settings);      break;
    case SCPI_MEAS_FREQ:   scope_display_freq(settings);      break;
    case SCPI_MEAS_PERIOD: scope_display_cycle(settings);     break;
    case SCPI_MEAS_PWIDTH: scope_display_time_plus(settings); break;
    default:               scope_display_time_min(settings);  break;
  }

  //"xxxHz" and the like: no valid measurement
  if(measurementtext[0] == 'x')
  {
    scpi_reply(SCPI_MEASURE_INVALID);
    return;
  }

  scpi_reply_float((double)print_value_last_value * 0.01 * scpi_power_of_1000((int32)print_value_last_scale - 4));
}

//:MEASure:ITEM? <item>[,<source>]
static void scpi_measure_item(uint32 suffix, uint8 query, const char *arg)
{
  uint32 item;
  uint32 length = 0;

  if(!query) return;

  for(item=0;item<SCPI_MEAS_COUNT;item++)
  {
    length = scpi_match_word(arg, scpi_measure_items[item]);

    if(length && ((arg[length] == 0) || (arg[length] == ',') || (arg[length] == ' '))) break;
  }

  if(item == SCPI_MEAS_COUNT)
  {
    scpi_set_error(*arg ? SCPI_ERR_ILLEGAL_VALUE : SCPI_ERR_MISSING_PARAM);
    scpi_reply(SCPI_MEASURE_INVALID);
    return;
  }

  arg += length;

  while(*arg == ' ') arg++;
  if(*arg == ',') arg++;

  scpi_measure(item, arg);
}

//:MEASure:<item>? [<source>]
#define SCPI_MEASURE_HANDLER(name, item) \
  static void name(uint32 suffix, uint8 query, const char *arg) { if(query) scpi_measure(item, arg); }

SCPI_MEASURE_HANDLER(scpi_measure_vmax,   SCPI_MEAS_VMAX)
SCPI_MEASURE_HANDLER(scpi_measure_vmin,   SCPI_MEAS_VMIN)
SCPI_MEASURE_HANDLER(scpi_measure_vpp,    SCPI_MEAS_VPP)
SCPI_MEASURE_HANDLER(scpi_measure_vavg,   SCPI_MEAS_VAVG)
SCPI_MEASURE_HANDLER(scpi_measure_vrms,   SCPI_MEAS_VRMS)
SCPI_MEASURE_HANDLER(scpi_measure_freq,   SCPI_MEAS_FREQ)
SCPI_MEASURE_HANDLER(scpi_measure_period, SCPI_MEAS_PERIOD)
SCPI_MEASURE_HANDLER(scpi_measure_pwidth, SCPI_MEAS_PWIDTH)
SCPI_MEASURE_HANDLER(scpi_measure_nwidth, SCPI_MEAS_NWIDTH)
SCPI_MEASURE_HANDLER(scpi_measure_pduty,  SCPI_MEAS_PDUTY)
SCPI_MEASURE_HANDLER(scpi_measure_nduty,  SCPI_MEAS_NDUTY)

static void scpi_trigger_mode(uint32 suffix, uint8 query, const char *arg)
{
  //Edge trigger is the only kind this scope has
  if(query) scpi_reply("EDGE");
  else if(!scpi_arg_is(arg, "EDGE")) scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
}

static void scpi_trigger_status(uint32 suffix, uint8 query, const char *arg)
{
  if(!query) return;

  if(!scopesettings.runstate)            scpi_reply("STOP");
  else if(disp_have_trigger)             scpi_reply("TD");
  else if(scopesettings.triggermode == 0) scpi_reply("AUTO");
  else                                   scpi_reply("WAIT");
}

static void scpi_trigger_sweep(uint32 suffix, uint8 query, const char *arg)
{
  //Firmware trigger mode: 0-auto, 1-single, 2-normal
  if(query)
  {
    scpi_reply((scopesettings.triggermode == 0) ? "AUTO" : (scopesettings.triggermode == 1) ? "SING" : "NORM");
  }
  else if(scpi_arg_is(arg, "AUTO"))   set_trigger_mode(0);
  else if(scpi_arg_is(arg, "SINGle")) set_trigger_mode(1);
  else if(scpi_arg_is(arg, "NORMal")) set_trigger_mode(2);
  else scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
}

static void scpi_trigger_source(uint32 suffix, uint8 query, const char *arg)
{
  uint8 channel2;

  if(query)
  {
    scpi_reply(scopesettings.triggerchannel ? "CHAN2" : "CHAN1");
    return;
  }

  if(scpi_arg_is(arg, "CHANnel1"))      channel2 = 0;
  else if(scpi_arg_is(arg, "CHANnel2")) channel2 = 1;
  else
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
    return;
  }

  scopesettings.triggerchannel = channel2;   //0-CH1, 1-CH2
  fpga_set_trigger_channel();
  scope_calculate_trigger_vertical_position();
}

static void scpi_trigger_slope(uint32 suffix, uint8 query, const char *arg)
{
  //Firmware trigger edge: 0-rising, 1-falling
  if(query)
  {
    scpi_reply(scopesettings.triggeredge ? "NEG" : "POS");
  }
  else if(scpi_arg_is(arg, "POSitive") || scpi_arg_is(arg, "NEGative"))
  {
    scopesettings.triggeredge = scpi_arg_is(arg, "NEGative");
    fpga_set_trigger_edge();
  }
  else
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
  }
}

static void scpi_trigger_level(uint32 suffix, uint8 query, const char *arg)
{
  //The firmware keeps the trigger level as a screen position, counted upwards in pixels like the
  //trace position of the channel. The voltage is the distance between the two; the zero volt
  //line is taken to be at the trace position.
  PCHANNELSETTINGS settings = scpi_channel(scopesettings.triggerchannel ? 2 : 1);
  double voltsperpixel = scpi_volts_per_pixel(settings->magnification, settings->displayvoltperdiv);
  double value;
  int32  position;

  if(query)
  {
    scpi_reply_float(((int32)scopesettings.triggerverticalposition - (int32)settings->traceposition) * voltsperpixel);
  }
  else if(!scpi_parse_float(arg, &value))
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
  }
  else
  {
    value /= voltsperpixel;
    position = (int32)settings->traceposition + (int32)((value < 0) ? (value - 0.5) : (value + 0.5));

    if((position < 0) || (position > 401))
    {
      scpi_set_error(SCPI_ERR_OUT_OF_RANGE);
    }
    else
    {
      scopesettings.triggerverticalposition = (uint16)position;
      fpga_set_trigger_level();
    }
  }
}

static void scpi_wave_source_cmd(uint32 suffix, uint8 query, const char *arg)
{
  if(query) scpi_reply((scpi_wave_source == 2) ? "CHAN2" : "CHAN1");
  else if(scpi_arg_is(arg, "CHANnel1")) scpi_wave_source = 1;
  else if(scpi_arg_is(arg, "CHANnel2")) scpi_wave_source = 2;
  else scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
}

static void scpi_wave_mode(uint32 suffix, uint8 query, const char *arg)
{
  uint8 raw;

  if(query)
  {
    scpi_reply(scpi_wave_raw ? "RAW" : "NORM");
    return;
  }

  if(scpi_arg_is(arg, "NORMal")) raw = 0;
  else if(scpi_arg_is(arg, "RAW") || scpi_arg_is(arg, "MAXimum")) raw = 1;
  else
  {
    scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
    return;
  }

  //Another mode has other points, so the range of the old one is dropped
  if(raw != scpi_wave_raw)
  {
    scpi_wave_raw   = raw;
    scpi_wave_start = 1;
    scpi_wave_stop  = 0;
  }
}

static void scpi_wave_start_cmd(uint32 suffix, uint8 query, const char *arg)
{
  double value;

  if(query) scpi_reply_int((int32)scpi_wave_start);
  else if(scpi_parse_float(arg, &value) && (value >= 1) && (value <= MAX_SAMPLE_BUFFER_SIZE)) scpi_wave_start = (uint32)value;
  else scpi_set_error(SCPI_ERR_OUT_OF_RANGE);
}

static void scpi_wave_stop_cmd(uint32 suffix, uint8 query, const char *arg)
{
  uint32 first;
  uint32 count;
  double value;

  scpi_wave_window(&first, &count);

  if(query) scpi_reply_int((int32)(scpi_wave_stop ? scpi_wave_stop : count));
  else if(scpi_parse_float(arg, &value) && (value >= 1) && (value <= MAX_SAMPLE_BUFFER_SIZE)) scpi_wave_stop = (uint32)value;
  else scpi_set_error(SCPI_ERR_OUT_OF_RANGE);
}

static void scpi_wave_status(uint32 suffix, uint8 query, const char *arg)
{
  //Reading the buffer never has to wait
  char text[24] = "IDLE,";
  uint32 first;
  uint32 count;

  if(!query) return;

  scpi_wave_window(&first, &count);
  *scpi_put_uint(&text[5], count, 1) = 0;
  scpi_reply(text);
}

static void scpi_nothing(uint32 suffix, uint8 query, const char *arg)
{
  //Rigol commands PC software sends that have nothing to do here: accepted, no effect
}

static void scpi_wave_format(uint32 suffix, uint8 query, const char *arg)
{
  //Only one byte per sample, as a binary block
  if(query) scpi_reply("BYTE");
  else if(!scpi_arg_is(arg, "BYTE")) scpi_set_error(SCPI_ERR_ILLEGAL_VALUE);
}

static uint32 scpi_wave_point_count(void)
{
  uint32 first;
  uint32 count;

  scpi_wave_window(&first, &count);

  return(count);
}

static void scpi_wave_points(uint32 suffix, uint8 query, const char *arg)
{
  if(query) scpi_reply_int((int32)scpi_wave_point_count());
}

//volts = (sample - YORigin - YREFerence) * YINCrement,  time = XORigin + index * XINCrement
static double scpi_wave_xincrement(void) { return(1.0 / scpi_sample_rate()); }
static double scpi_wave_xorigin(void)
{
  uint32 first;
  uint32 count;

  //Time of the first point of the mode; zero is the trigger point
  scpi_wave_window(&first, &count);

  return(((double)first - (double)disp_trigger_index) / scpi_sample_rate());
}
static double scpi_wave_yincrement(void) { return(scpi_volts_per_sample(scpi_channel(scpi_wave_source))); }
static int32  scpi_wave_yorigin(void)    { return(-scpi_sample_dc_shift(scpi_channel(scpi_wave_source))); }

static void scpi_wave_xinc(uint32 suffix, uint8 query, const char *arg) { if(query) scpi_reply_float(scpi_wave_xincrement()); }
static void scpi_wave_xor(uint32 suffix, uint8 query, const char *arg)  { if(query) scpi_reply_float(scpi_wave_xorigin()); }
static void scpi_wave_xref(uint32 suffix, uint8 query, const char *arg) { if(query) scpi_reply("0"); }
static void scpi_wave_yinc(uint32 suffix, uint8 query, const char *arg) { if(query) scpi_reply_float(scpi_wave_yincrement()); }
static void scpi_wave_yor(uint32 suffix, uint8 query, const char *arg)  { if(query) scpi_reply_int(scpi_wave_yorigin()); }
static void scpi_wave_yref(uint32 suffix, uint8 query, const char *arg) { if(query) scpi_reply_int(SCPI_WAVE_YREFERENCE); }

static void scpi_wave_preamble(uint32 suffix, uint8 query, const char *arg)
{
  //<format>,<type>,<points>,<count>,<xincrement>,<xorigin>,<xreference>,<yincrement>,<yorigin>,<yreference>
  char  text[128];
  char *ptr = text;

  if(!query) return;

  *ptr++ = '0'; *ptr++ = ',';                                   //BYTE
  *ptr++ = scpi_wave_raw ? '2' : '0'; *ptr++ = ',';             //NORMal or RAW
  ptr = scpi_put_uint(ptr, scpi_wave_point_count(), 1); *ptr++ = ',';
  *ptr++ = '1'; *ptr++ = ',';                                   //Not averaged
  ptr = scpi_put_float(ptr, scpi_wave_xincrement()); *ptr++ = ',';
  ptr = scpi_put_float(ptr, scpi_wave_xorigin());    *ptr++ = ',';
  *ptr++ = '0'; *ptr++ = ',';
  ptr = scpi_put_float(ptr, scpi_wave_yincrement()); *ptr++ = ',';
  ptr = scpi_put_int(ptr, scpi_wave_yorigin());      *ptr++ = ',';
  ptr = scpi_put_int(ptr, SCPI_WAVE_YREFERENCE);
  *ptr = 0;

  scpi_reply(text);
}

//:WAVeform:DATA? the way a Rigol DS1052E answers it, which is what sigrok's rigol-ds driver expects
//of that model: a block of 600 points spread over the NORMal mode points, no line feed after it, and
//  volts = (128 - byte) * (volts per division / 25.6) - channel offset
static void scpi_wave_data_rigol(void)
{
  static uint8 points[SCPI_RIGOL_POINTS];

  PCHANNELSETTINGS settings = scpi_channel(scpi_wave_source);
  double voltspersample = scpi_volts_per_sample(settings);
  double stepspervolt   = SCPI_RIGOL_STEPS_PER_DIV / scpi_volts_per_div(settings, settings->displayvoltperdiv);
  double offset         = scpi_channel_offset_volts(settings);
  int32  shift          = scpi_sample_dc_shift(settings) - SCPI_WAVE_YREFERENCE;
  uint8  wasraw         = scpi_wave_raw;
  uint32 first;
  uint32 count;
  uint32 index;
  double value;

  scpi_wave_raw = 0;
  scpi_wave_window(&first, &count);
  scpi_wave_raw = wasraw;

  for(index=0;index<SCPI_RIGOL_POINTS;index++)
  {
    value = ((int32)settings->tracebuffer[first + ((index * count) / SCPI_RIGOL_POINTS)] + shift) * voltspersample;
    value = 128.0 - ((value + offset) * stepspervolt);

    if(value < 0.0)   value = 0.0;
    if(value > 255.0) value = 255.0;

    points[index] = (uint8)(value + 0.5);
  }

  usb_CDC_send_text("#800000600");
  usb_CDC_send_data(points, SCPI_RIGOL_POINTS);
  usb_CDC_in_ep_callback();
}

static void scpi_wave_data(uint32 suffix, uint8 query, const char *arg)
{
  //Binary block: "#9" + nine digit byte count + the raw samples + line feed
  char   header[12];
  uint32 first;
  uint32 count;
  uint32 stop;

  if(!query) return;

  //The channel can be named in the query itself (:WAVeform:DATA? CHANnel2)
  if(scpi_arg_is(arg, "CHANnel1")) scpi_wave_source = 1;
  else if(scpi_arg_is(arg, "CHANnel2")) scpi_wave_source = 2;

  if(scpi_rigol_identity)
  {
    scpi_wave_data_rigol();
    return;
  }

  //Narrow the points of the mode down to the STARt..STOP range
  scpi_wave_window(&first, &count);

  stop = (scpi_wave_stop && (scpi_wave_stop < count)) ? scpi_wave_stop : count;

  if(scpi_wave_start > stop)
  {
    //Nothing in the range: an empty block, so that the PC does not wait for data
    scpi_set_error(SCPI_ERR_OUT_OF_RANGE);
    first += stop;
    count  = 0;
  }
  else
  {
    first += scpi_wave_start - 1;
    count  = stop - scpi_wave_start + 1;
  }

  header[0] = '#';
  header[1] = '9';
  *scpi_put_uint(&header[2], count, 9) = 0;

  usb_CDC_send_text(header);
  usb_CDC_in_ep_callback();
  usb_CDC_send_data(&scpi_channel(scpi_wave_source)->tracebuffer[first], count);
  usb_CDC_in_ep_callback();
  usb_CDC_send_text("\n");
  usb_CDC_in_ep_callback();
}

static void scpi_display_data(uint32 suffix, uint8 query, const char *arg)
{
  //Binary block holding a complete bitmap file (800 x 480, 16 bits per pixel), the same
  //format the scope writes to the SD card. Any parameters (Rigol: color, invert, format) are ignored.
  //The transmit ring buffer only drains in usb_CDC_in_ep_callback, so the picture goes out in pieces.
  const uint32 chunk = 16384;
  uint8  *frame = (uint8 *)maindisplaybuffer;
  uint32  sent  = 0;
  uint32  size;
  char    header[12];

  if(!query) return;

  header[0] = '#';
  header[1] = '9';
  *scpi_put_uint(&header[2], PICTURE_FILE_SIZE, 9) = 0;

  usb_CDC_send_text(header);
  usb_CDC_send_data((uint8 *)bmpheader, PICTURE_HEADER_SIZE);
  usb_CDC_in_ep_callback();

  while(sent < PICTURE_DATA_SIZE)
  {
    size = PICTURE_DATA_SIZE - sent;

    if(size > chunk) size = chunk;

    usb_CDC_send_data(&frame[sent], size);
    usb_CDC_in_ep_callback();

    sent += size;
  }

  usb_CDC_send_text("\n");
  usb_CDC_in_ep_callback();
}

//----------------------------------------------------------------------------------------------------------------------------------

typedef struct
{
  const char  *pattern;
  SCPIHANDLER  handler;
  uint8        noparameter;      //1 for a command that is an action and takes no parameter
} SCPICOMMAND;

static const SCPICOMMAND scpi_commands[] =
{
  { "*IDN",                    scpi_idn },
  { "*OPC",                    scpi_opc },
  { "*CLS",                    scpi_cls, 1 },
  { "*ESR",                    scpi_zero },
  { "*STB",                    scpi_zero },
  { "SYSTem:ERRor",            scpi_system_error },
  { "SYSTem:ERRor:NEXT",       scpi_system_error },
  { "RUN",                     scpi_run, 1 },
  { "STOP",                    scpi_stop, 1 },
  { "SINGle",                  scpi_single, 1 },
  { "CHANnel#:DISPlay",        scpi_channel_display },
  { "CHANnel#:COUPling",       scpi_channel_coupling },
  { "CHANnel#:SCALe",          scpi_channel_scale },
  { "CHANnel#:PROBe",          scpi_channel_probe },
  { "CHANnel#:INVert",         scpi_channel_invert },
  { "CHANnel#:OFFSet",         scpi_channel_offset },
  { "TIMebase:SCALe",          scpi_timebase_scale },
  { "TIMebase:MAIN:SCALe",     scpi_timebase_scale },
  { "TIMebase:OFFSet",         scpi_timebase_offset },
  { "TIMebase:MAIN:OFFSet",    scpi_timebase_offset },
  { "ACQuire:SRATe",           scpi_acquire_srate },
  { "ACQuire:MDEPth",          scpi_acquire_mdepth },
  { "ACQuire:TYPE",            scpi_acquire_type },
  { "ACQuire:AVERages",        scpi_acquire_averages },
  { "MEASure:ITEM",            scpi_measure_item },
  { "MEASure:VMAX",            scpi_measure_vmax },
  { "MEASure:VMIN",            scpi_measure_vmin },
  { "MEASure:VPP",             scpi_measure_vpp },
  { "MEASure:VAVG",            scpi_measure_vavg },
  { "MEASure:VAVerage",        scpi_measure_vavg },      //Rigol DS1000E spelling
  { "MEASure:VRMS",            scpi_measure_vrms },
  { "MEASure:FREQuency",       scpi_measure_freq },
  { "MEASure:PERiod",          scpi_measure_period },
  { "MEASure:PWIDth",          scpi_measure_pwidth },
  { "MEASure:NWIDth",          scpi_measure_nwidth },
  { "MEASure:PDUTy",           scpi_measure_pduty },
  { "MEASure:PDUTycycle",      scpi_measure_pduty },     //Rigol DS1000E spelling
  { "MEASure:NDUTy",           scpi_measure_nduty },
  { "MEASure:NDUTycycle",      scpi_measure_nduty },     //Rigol DS1000E spelling
  { "TRIGger:MODE",            scpi_trigger_mode },
  { "TRIGger:STATus",          scpi_trigger_status },
  { "TRIGger:SWEep",           scpi_trigger_sweep },
  { "TRIGger:EDGe:SOURce",     scpi_trigger_source },
  { "TRIGger:EDGe:SLOPe",      scpi_trigger_slope },
  { "TRIGger:EDGe:LEVel",      scpi_trigger_level },
  { "WAVeform:SOURce",         scpi_wave_source_cmd },
  { "WAVeform:MODE",           scpi_wave_mode },
  { "WAVeform:FORMat",         scpi_wave_format },
  { "WAVeform:POINts",         scpi_wave_points },
  { "WAVeform:POINts:MODE",    scpi_wave_mode },
  { "WAVeform:STARt",          scpi_wave_start_cmd },
  { "WAVeform:STOP",           scpi_wave_stop_cmd },
  { "WAVeform:STATus",         scpi_wave_status },
  { "WAVeform:BEGin",          scpi_nothing, 1 },
  { "WAVeform:END",            scpi_nothing, 1 },
  { "WAVeform:RESet",          scpi_nothing, 1 },
  { "ACQuire:MEMDepth",        scpi_nothing },       //Rigol DS1000E: NORMal or LONG memory
  { "KEY:LOCK",                scpi_nothing },       //Rigol DS1000E: lock the front panel keys
  { "WAVeform:PREamble",       scpi_wave_preamble },
  { "WAVeform:DATA",           scpi_wave_data },
  { "WAVeform:XINCrement",     scpi_wave_xinc },
  { "WAVeform:XORigin",        scpi_wave_xor },
  { "WAVeform:XREFerence",     scpi_wave_xref },
  { "WAVeform:YINCrement",     scpi_wave_yinc },
  { "WAVeform:YORigin",        scpi_wave_yor },
  { "WAVeform:YREFerence",     scpi_wave_yref },
  { "DISPlay:DATA",            scpi_display_data },
};

//Run one command (no ';' in it)
static void scpi_execute_one(const char *text)
{
  const char *rest;
  uint32      suffix;
  uint32      index;
  uint8       query = 0;

  while((*text == ' ') || (*text == '\t')) text++;

  if(*text == 0) return;

  //The leading colon is optional
  if(*text == ':') text++;

  for(index=0;index<(sizeof(scpi_commands) / sizeof(SCPICOMMAND));index++)
  {
    rest = scpi_match_header(text, scpi_commands[index].pattern, &suffix);

    if(rest)
    {
      if(*rest == '?')
      {
        query = 1;
        rest++;
      }

      while((*rest == ' ') || (*rest == '\t')) rest++;

      //A setting command needs its parameter, except the ones that are an action by themselves
      if(!query && (*rest == 0) && !scpi_commands[index].noparameter)
      {
        scpi_set_error(SCPI_ERR_MISSING_PARAM);
        return;
      }

      scpi_commands[index].handler(suffix, query, rest);
      return;
    }
  }

  scpi_set_error(SCPI_ERR_UNDEFINED_HDR);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scpi_set_rigol_identity(uint8 rigol)
{
  scpi_rigol_identity = (rigol != 0);
}

//----------------------------------------------------------------------------------------------------------------------------------

uint8 scpi_get_rigol_identity(void)
{
  return(scpi_rigol_identity);
}

//----------------------------------------------------------------------------------------------------------------------------------

void scpi_execute(char *line)
{
  char *start = line;
  char *ptr;

  //Split on ';' and take off trailing blanks of each part
  while(1)
  {
    ptr = start;

    while(*ptr && (*ptr != ';')) ptr++;

    char  last = *ptr;
    char *end  = ptr;

    while((end > start) && ((end[-1] == ' ') || (end[-1] == '\t'))) end--;

    *end = 0;

    scpi_execute_one(start);

    if(last == 0) break;

    start = ptr + 1;
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
