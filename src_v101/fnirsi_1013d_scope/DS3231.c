//The connections are:
//  PA2:  SDA
//  PA3:  SCL

#include "variables.h"
#include "touchpanel.h"
#include "DS3231.h"

//v1.01c4: the bus free time before every transaction with the clock chip (tBUF of the DS3231 is 1.3 us; the bit-bang
//gives only about 1 .. 2.5 us between a STOP and the next START, so a read right after another one was missed)
#define RTC_BUS_FREE_DELAY   20     //tp_delay units, about 3 .. 5 us

static void rtc_bus_free(void)
{
  tp_delay(RTC_BUS_FREE_DELAY);
}

//v1.01c4: the temperature registers 0x11 / 0x12; 0xFF 0xFF is no answer (pull-up): read once more. 1 when valid.
static uint32 rtc_read_temp(uint8 *t)
{
#if 0 //v1.01m3: 3 tries (the chip on the I2C of the touch panel sometimes does not answer twice in a row)
  rtc_bus_free();
  tp_i2c_read_data(RTC_DEVICE_ADDR, 0x11, t, 2);

  if((t[0] == 0xFF) && (t[1] == 0xFF))
  {
    rtc_bus_free();
    tp_i2c_read_data(RTC_DEVICE_ADDR, 0x11, t, 2);
  }
#endif
  uint32 k;

  for(k = 0; k < 3; k++)
  {
    rtc_bus_free();
    tp_i2c_read_data(RTC_DEVICE_ADDR, 0x11, t, 2);

    if(!((t[0] == 0xFF) && (t[1] == 0xFF)))
      break;
  }

  return(!((t[0] == 0xFF) && (t[1] == 0xFF)));
}

//*****************************************************************************
//*****************************************************************************
void readtime(void)                     //Read time for display to main screen
	{
      uint8 buffertimeX[3];
      uint8 jedsec,jedmin,jedhod,dessec,desmin,deshod;

      //if (onoffRTC)
      if (onoffRTC && rtc_present)     //v1.01c3: only from a chip that answered
      { rtc_bus_free();     //v1.01c4
        tp_i2c_read_data(RTC_DEVICE_ADDR, 0x00, buffertimeX, 3);
        
        dessec=buffertimeX[0]>>4;
        dessec&=7;
        jedsec=buffertimeX[0]&15;

        desmin=buffertimeX[1]>>4;
        desmin&=7;
        jedmin=buffertimeX[1]&15;

        deshod=buffertimeX[2]>>4;
        deshod&=3;
        jedhod=buffertimeX[2]&15;
      }
      else 
      {
        deshod = hour / 10;
        jedhod = hour % 10;

        desmin = minute / 10;
        jedmin = minute % 10;

        dessec = sec / 10;
        jedsec = sec % 10;  
      }

      //if(deshod)buftime[0]=deshod+48; else buftime[0]=' ';
      buffertime[0]=deshod+48;
      buffertime[1]=jedhod+48;
      buffertime[2]=':';
      buffertime[3]=desmin+48;
      buffertime[4]=jedmin+48;
      buffertime[5]=':';
      buffertime[6]=dessec+48;
      buffertime[7]=jedsec+48;
      buffertime[8]=0;           //end of string   
	}
//------------------------------------------------------------------------------
//******************************************************************************
void settime (void)                     //Write time to DS3231
	{
      //start register for writing
      uint8 RTC_CMD_REG = 0; //write to sec register
      uint8 buffertimeX[3];
        
      buffertimeX[0]=0;               //set 0sec
        
      buffertimeX[1]=(minute/10)<<4;  //set min
      buffertimeX[1]|=(minute%10);

      buffertimeX[2]=(hour/10)<<4;    //set hour
      buffertimeX[2]|=(hour%10);
        
      //if(onoffRTC)
      if(onoffRTC && rtc_present)     //v1.01c3: write to the chip only when it answered
      {
        rtc_bus_free();     //v1.01c4
        tp_i2c_send_data(RTC_DEVICE_ADDR, RTC_CMD_REG, buffertimeX, 3);
      }
      return;
	}
//****************************************************************
//*************************  Send DATE  **************************
//****************************************************************
void setdate (void)                   //Write date to DS3231
	{
      //start register for writing
      uint8 RTC_CMD_REG = 3;          //write to day register
      uint8 buffertimeX[4];
       
      buffertimeX[0]=6;               //set day
       
      buffertimeX[1]=(day/10)<<4;     //set date
      buffertimeX[1]|=(day%10);
        
      buffertimeX[2]=(month/10)<<4;   //set month
      buffertimeX[2]|=(month%10);

      buffertimeX[3]=(year/10)<<4;    //set year 20xx 00 to 99
      buffertimeX[3]|=(year%10);
        
      //if(onoffRTC)
      if(onoffRTC && rtc_present)     //v1.01c3: write to the chip only when it answered
      {
        rtc_bus_free();     //v1.01c4
        tp_i2c_send_data(RTC_DEVICE_ADDR, RTC_CMD_REG, buffertimeX, 4);
      }
      return;
	}
//****************************************************************
//*************************  Send TIME ***************************
//****************************************************************
void hourUp (void)
	{
      if (hour<23) hour++; else hour=0;
      settime();
      return;
	}

void hourDown (void)
	{
	 if (hour>0) hour--; else hour=23;
     settime();
	 return;
	}
//--------------------------------------------------
void minuteUp (void)
	{
	 if (minute<59) minute++; else minute=0;
     settime();
	 return;
	}

void minuteDown (void)
	{
	 if (minute>0) minute--; else minute=59;
     settime();
	 return;
	}
//------------------------------------------------------------------------------
void dayUp (void)
    {
     uint8 maxday = 31;      
     if ((month==4)|(month==6)|(month==9)|(month==11)) maxday=30;
     if (month==2) maxday=29;
    
     if (day<maxday) day++; else day=1;
     setdate();
     return;
    }
void dayDown (void)
    {
     uint8 maxday = 31;      
     if ((month==4)|(month==6)|(month==9)|(month==11)) maxday=30;
     if (month==2) maxday=29;
    
     if (day>1) day--; else day=maxday;
     setdate();
     return;
    }
//--------------------------------------------------
void monthUp (void)
    {
     if (month<12) month++; else month=1;
     setdate();
     return;
    }
void monthDown (void)
    {
     if (month>1) month--; else month=12;
     setdate();
     return;
    }
//--------------------------------------------------
void yearUp (void)
    {
    if (year<40) year++; else year=25;
    setdate();
    return;
    }
void yearDown (void)
    {
    if (year>25) year--; else year=40;
    setdate();
    return;
    }
//------------------------------------------------------------------------------
//******************************************************************************
 void modnametoRTC ( int8 *d, int8 *s )
  {  
   while(*d) d++;
   *d=0;
   d++;
    while(*s) 
    {
       *d = *s;
       d++; 
       s++;
    }
   *d=0; 
  }
 
  void modnameClearRTC ( int8 *d )
  {  
   while(*d) d++;
   d++;
    while(*d) 
    {
      *d = 0;      //insert 0 null
      d++;     
    }
  }
//------------------------------------------------------------------------------
//****************************************************************************** 
void readnameRTC(void)                  //Read time for use time stamp in file
	{
	uint8 buffertimeX[7];
    uint8 jedsec,jedmin,jedhod,dessec,desmin,deshod,dated,datej,monthd,monthj,yeard,yearj;

    //tp_i2c_read_data(RTC_DEVICE_ADDR, 0x00, buffertimeX, 7);
    rtc_read_regs(buffertimeX);     //v1.01c3: from the chip when it answered, else from the time variables

	dessec=buffertimeX[0]>>4;
	dessec&=7;
	jedsec=buffertimeX[0]&15;

	desmin=buffertimeX[1]>>4;
	desmin&=7;
	jedmin=buffertimeX[1]&15;

	deshod=buffertimeX[2]>>4;
	deshod&=3;
    jedhod=buffertimeX[2]&15;
        
    //day=buftimeX[3]&7;
        
	dated=buffertimeX[4]>>4;
	dated&=3;
    datej=buffertimeX[4]&15;
        
	monthd=buffertimeX[5]>>4;
	monthd&=1;
    monthj=buffertimeX[5]&15;

    yeard=buffertimeX[6]>>4;
	yeard&=15;
    yearj=buffertimeX[6]&15;
        
    filenameRTC[0]= yeard+48;
    filenameRTC[1]= yearj+48;
    filenameRTC[2]=monthd+48;
    filenameRTC[3]=monthj+48;
    filenameRTC[4]= dated+48;
    filenameRTC[5]= datej+48; 
    filenameRTC[6]='-';
    filenameRTC[7]= deshod+48;
    filenameRTC[8]= jedhod+48;
    filenameRTC[9]= desmin+48;
    filenameRTC[10]=jedmin+48;     
    filenameRTC[11]=dessec+48;
    filenameRTC[12]=jedsec+48;
        
    filenameRTC[13]=0;           //end of string 
	}
//;-----------------------------------------------------------------------------
//******************************************************************************
void decodethumbnailfilename (int8 *s)
  {
  uint8 x=0;
  uint8 dx=0;
   
  //v1.00v5: the file name starts after the last backslash of the folder (the folders no longer all end in 's')
  {
    int8 *p = s;

    while(*p)
      {
      if (*p=='\\') s = p + 1;
      p++;
      }
  }

   //copy *s to filenameRTC  
  while(*s) 
    {
    filenameRTC[x] = *s;
    s++;
    x++;
    }
   
  s++;
  if  (*s!=0)  //file wihtout RTC, no write to display
    {
    s--;
    filenameRTC[x]=' ';
    x++;
    filenameRTC[x]='2';
    x++;
    filenameRTC[x]='0';
    x++;
    s++;
    }
   
   //copy *s to filenameRTC  
  while(*s) 
    {
    filenameRTC[x] = *s;
    if (dx==1) {x++;filenameRTC[x]='.';}
    if (dx==3) {x++;filenameRTC[x]='.';}
    if (dx==8) {x++;filenameRTC[x]=':';}
    if (dx==10) {x++;filenameRTC[x]=':';}
    s++;
    x++;
    dx++;
    }  
  filenameRTC[x++]=0;
  }
//;-----------------------------------------------------------------------------
//******************************************************************************
DWORD get_fattime (void)
  {
    uint8   tm_sec = 0;
    uint8   tmp;
    uint8   bufferfattime[7];
    
    //if(onoffRTC)
    if(onoffRTC && rtc_present)     //v1.01c3: without the chip the time variables (build time or set by hand)
    { //RTC on
      rtc_bus_free();     //v1.01c4
      tp_i2c_read_data(RTC_DEVICE_ADDR, 0x00, bufferfattime, 7);
  
      tmp=(bufferfattime[0]>>4)&7;	
      tm_sec=(bufferfattime[0]&15)+(10*tmp);

      tmp=(bufferfattime[1]>>4)&7;	
      minute=(bufferfattime[1]&15)+(10*tmp);

      tmp=(bufferfattime[2]>>4)&3;	
      hour=(bufferfattime[2]&15)+(10*tmp);

      tmp=(bufferfattime[4]>>4)&3;	
      day=(bufferfattime[4]&15)+(10*tmp);

      tmp=(bufferfattime[5]>>4)&1;	
      month=(bufferfattime[5]&15)+(10*tmp);

      tmp=(bufferfattime[6]>>4)&15;	
      year=(bufferfattime[6]&15)+(10*tmp);
    } 

      //return date and time (FATtime original year-1980)
    return (DWORD)(year+20) << 25 |
           (DWORD)(month) << 21 |
           (DWORD)(day) << 16 |
           (DWORD)(hour) << 11 |
           (DWORD)minute << 5 |
           (DWORD)tm_sec >> 1;
  }

//------------------------------------------------------------------------------
//******************************************************************************
uint8 readtemperature(void)     //Read temperature for scope_diagnostic_screen
  {
#if 0     //v1.01c4: whenever the chip answered (only DS3231), with the bus free time and the 0xFF check
    //if(onoffRTC)
    if(onoffRTC && rtc_present && (rtc_type == RTC_TYPE_DS3231))     //v1.01c3: only a DS3231 has the temperature
    {
      uint8 buffer[2];
      uint8 tMSB;

      tp_i2c_read_data(RTC_DEVICE_ADDR, 0x11, buffer, 2);
      tMSB = buffer[0];
      return tMSB;
    }
#endif
    if(rtc_present)
    {
      uint8 buffer[2];

      if(rtc_read_temp(buffer))
        return buffer[0];
    }
    return 99;
  }
//;-----------------------------------------------------------------------------
//******************************************************************************
//v1.01c3: presence of the clock chip

//A BCD byte with both digits 0..9 and a value from min to max
static uint32 rtc_bcd_ok(uint8 v, uint8 min, uint8 max)
{
  return(((v & 15) <= 9) && ((v >> 4) <= 9) && (v >= min) && (v <= max));
}

static uint8 rtc_to_bcd(uint8 v)
{
  return((uint8)(((v / 10) << 4) | (v % 10)));
}

//v1.01c4: only DS3231 (rtc_type RTC_TYPE_DS3231 when present), the DS1307 check below is in #if 0
//The chip answers 0xD0 with an ACK and its time registers 0x00..0x06 are valid BCD: rtc_present 1. A sensible temperature
//in 0x11 / 0x12 (-40..85 degrees, the low 6 bits of 0x12 zero) gives a DS3231, else a DS1307 compatible chip.
//Called at the start and when the Clock tab of the settings opens.
void rtc_probe(void)
{
  uint8  b[7], t[2], h;
  uint32 ok, i;

  rtc_present = 0;
  rtc_type    = RTC_TYPE_NONE;

  //Write the register address 0, then read the 7 time registers, every ACK of the device checked
  rtc_bus_free();     //v1.01c4
  tp_i2c_send_start();
  ok = tp_i2c_send_byte_ack(RTC_DEVICE_ADDR);

  if(ok)
    ok = tp_i2c_send_byte_ack(0x00);

  if(ok)
  {
    tp_i2c_send_start();
    ok = tp_i2c_send_byte_ack(RTC_DEVICE_ADDR | 1);
  }

  if(ok)
  {
    for(i = 0; i < 7; i++)
    {
      b[i] = tp_i2c_read_byte();

      if(i < 6)
        tp_i2c_clock_ack();
      else
        tp_i2c_clock_nack();
    }
  }

  tp_i2c_send_stop();

  if(!ok)
    return;

  //Seconds (bit 7 the clock halt of a DS1307), minutes, day of the week, date, month (bit 7 the century of a DS3231), year
  if(!rtc_bcd_ok(b[0] & 0x7F, 0x00, 0x59) || !rtc_bcd_ok(b[1], 0x00, 0x59) || !rtc_bcd_ok(b[3], 0x01, 0x07) ||
     !rtc_bcd_ok(b[4], 0x01, 0x31) || !rtc_bcd_ok(b[5] & 0x7F, 0x01, 0x12) || !rtc_bcd_ok(b[6], 0x00, 0x99))
    return;

  //Hours: 24 hour mode 0..23, 12 hour mode (bit 6) 1..12 with AM / PM in bit 5
  h = b[2];

  if(h & 0x40)
  {
    if(!rtc_bcd_ok(h & 0x1F, 0x01, 0x12))
      return;
  }
  else if(!rtc_bcd_ok(h, 0x00, 0x23))
    return;

  rtc_present = 1;

#if 0     //v1.01c4: only DS3231 (the type check by the temperature read right after the time read failed, tBUF)
  tp_i2c_read_data(RTC_DEVICE_ADDR, 0x11, t, 2);

  if(((signed char)t[0] >= -40) && ((signed char)t[0] <= 85) && !(t[1] & 0x3F))
    rtc_type = RTC_TYPE_DS3231;
  else
    rtc_type = RTC_TYPE_DS1307;
#endif
  (void)t;
  rtc_type = RTC_TYPE_DS3231;
}

//The 7 time registers (BCD as in the chip): from the chip when it answered, else from the time variables (build time
//or set by hand), so no 0xFF of a missing chip is used
void rtc_read_regs(uint8 *b)
{
  if(rtc_present)
  {
    rtc_bus_free();     //v1.01c4
    tp_i2c_read_data(RTC_DEVICE_ADDR, 0x00, b, 7);
    return;
  }

  b[0] = rtc_to_bcd(sec);
  b[1] = rtc_to_bcd(minute);
  b[2] = rtc_to_bcd(hour);
  b[3] = 1;
  b[4] = rtc_to_bcd(day);
  b[5] = rtc_to_bcd(month);
  b[6] = rtc_to_bcd(year);
}

//The temperature of a DS3231 in 1/4 degrees; 0 when there is none (no chip or no valid answer; v1.01c4: also with the
//clock off)
uint32 rtc_temperature_q(int32 *q)
{
  uint8 t[2];

#if 0     //v1.01c4: whenever the chip answered, with the bus free time; 0xFF 0xFF (no answer) is not shown
  if(!onoffRTC || !rtc_present || (rtc_type != RTC_TYPE_DS3231))
    return(0);

  tp_i2c_read_data(RTC_DEVICE_ADDR, 0x11, t, 2);
#endif
  if(!rtc_present || !rtc_read_temp(t))
    return(0);

  *q = ((int32)(signed char)t[0] * 4) + (t[1] >> 6);
  return(1);
}
//;-----------------------------------------------------------------------------
//******************************************************************************
//******************************** End DS3231 **********************************
//******************************************************************************


