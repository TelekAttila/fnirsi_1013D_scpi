//----------------------------------------------------------------------------------------------------------------------------------
//v1.01g0: USB Host on the F1C100s OTG controller (MUSB, sunxi register layout), polling, no interrupts.
//For a USB serial generator (CH340 / CH341 or CDC-ACM) on the scope's USB port. The scope gives no 5 V on its USB
//port: an OTG adapter with a 5 V feed (Y cable) is needed. The code is in usb_interface.c (section "USB HOST").
//----------------------------------------------------------------------------------------------------------------------------------

#ifndef USB_HOST_H
#define USB_HOST_H

#include "types.h"

//States
#define UH_STATE_OFF         0     //controller in device mode
#define UH_STATE_WAIT        1     //host on, no device
#define UH_STATE_READY       2     //serial device set up, data can go
#define UH_STATE_ERROR       3     //a device is there but it failed or is not a USB serial device

//Kinds of device found
#define UH_DEV_NONE          0
#define UH_DEV_CH340         1
#define UH_DEV_CDC           2
#define UH_DEV_GENERIC       3     //unknown (v1.01g2: not used, state error)
#define UH_DEV_CP210X        4     //v1.01g2: Silicon Labs
#define UH_DEV_FTDI          5     //v1.01g2: FTDI (2 status bytes before the data of each IN packet)
#define UH_DEV_PL2303        6     //v1.01g2: Prolific
#define UH_DEV_FX2           7     //v1.01i9: FX2 logic analyzer (logic_analyzer.c)

//v1.01i9: result of a bulk IN capture (logic analyzer)
#define UH_CAP_FULL          0     //all bytes received
#define UH_CAP_NODATA        1     //nothing came at the start
#define UH_CAP_STOPPED       2     //the data stopped before the end
#define UH_CAP_ERROR         3     //error / stall on the endpoint (csr), or no device

typedef struct
{
  uint32 bytes;
  uint32 packets;
  uint32 t_start;      //ms ticks: capture called, first packet, last packet
  uint32 t_first;
  uint32 t_last;
  uint32 csr;
  uint32 reason;
} UH_CAPTURE;

void   usb_host_start(uint32 baud, const char *format);   //switch to host (format "8N1", "8E1", "8O1", "8N2")
void   usb_host_stop(void);                                //back to device mode as set (USB_CH340)
void   usb_host_forget(void);                              //usb_device_init took the controller back
uint32 usb_host_active(void);
uint32 usb_host_state(void);
uint32 usb_host_device(void);
void   usb_host_poll(void);                                //connect, disconnect, set up; call often
uint32 usb_host_write(const uint8 *data, uint32 length);   //1 when all sent
int32  usb_host_read(uint8 *buffer, uint32 size);          //bytes read, 0 none, never waits
void   usb_host_set_chip(const char *usb);                 //v1.01g2: profile usb= (auto, ch340, cdc, cp210x, ftdi, pl2303)
void   usb_host_set_line(uint32 baud, const char *format); //v1.01g2: new line settings, chip set up again when connected
uint32 usb_host_stats(void);                                //diagnostics T / E / R (Dusan)
uint32 usb_host_debug(void);

//v1.01i9: logic analyzer
int32  usb_host_ctrl(uint8 reqtype, uint8 request, uint16 value, uint16 index, uint8 *data, uint16 length);
int32  usb_host_ctrl_quiet(uint8 reqtype, uint8 request, uint16 value, uint16 index, uint8 *data, uint16 length);
uint32 usb_host_vidpid(void);                               //(VID << 16) | PID of the device
uint32 usb_host_high_speed(void);                           //1 = high speed (480 Mbit/s)
uint32 usb_host_enum_count(void);                           //+ 1 for every finished enumeration
void   usb_host_bulk_in_open(uint32 ep, uint32 clear_toggle);
void   usb_host_bulk_in_arm(void);
void   usb_host_bulk_in_capture(uint8 *buf, uint32 size, uint32 first_ms, uint32 idle_ms, UH_CAPTURE *c);
typedef uint32 (*UH_PACKET_CB)(uint32 pos, uint32 n, uint32 total);   //v1.01j2: 1 = stop
void   usb_host_bulk_in_ring(uint8 *buf, uint32 size, uint32 first_ms, uint32 idle_ms, UH_PACKET_CB cb, UH_CAPTURE *c);   //v1.01j2
uint32 usb_host_last_csr0(void);                             //v1.01j1: CSR0 of the last failed control transfer

#endif /* USB_HOST_H */
