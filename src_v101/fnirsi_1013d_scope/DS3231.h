
//#define DS3231_W 0xD0     // 0x4E	//write
//#define DS3231_R 0xD1     // 0x4F 	//read

#define RTC_DEVICE_ADDR    0xD0

#include "types.h"

void iniDS3231(void);   //not implement

void readtime(void);

void settime(void);
void setdate(void);

void hourUp (void);
void hourDown (void);
void minuteUp (void);
void minuteDown (void);

void dayUp (void);
void dayDown (void);
void monthUp (void);
void monthDown (void);
void yearUp (void);
void yearDown (void);

void modnametoRTC ( int8 *d, int8 *s );
void modnameClearRTC ( int8 *d );
void readnameRTC (void);
void decodethumbnailfilename (int8 *s );

DWORD get_fattime (void);
uint8 readtemperature(void);

//v1.01c3: presence of the clock chip (ACK of 0xD0 and valid BCD time registers), its type, the time registers from the chip
//or (without it) from the variables, the temperature in 1/4 degrees
#define RTC_TYPE_NONE      0
#define RTC_TYPE_DS3231    1
#define RTC_TYPE_DS1307    2

void   rtc_probe(void);
void   rtc_read_regs(uint8 *b);
uint32 rtc_temperature_q(int32 *q);

