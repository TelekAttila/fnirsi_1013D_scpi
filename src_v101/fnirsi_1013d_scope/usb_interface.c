//----------------------------------------------------------------------------------------------------------------------------------

#include "ccu_control.h"
#include "usb_interface.h"
#include "interrupt.h"
#include "timer.h"
#include "display_lib.h"
#include "scope_functions.h"

#include "mass_storage_class.h"
#include "cdc_class.h"
#include "PC_interface.h"
#include "usb_host.h"     //v1.01g0
#include "generator.h"    //v1.01g2: glog_tick
#include "remote.h"       //remote control: '#' commands and SCPI

#include <string.h>

//----------------------------------------------------------------------------------------------------------------------------------

void usb_device_irq_handler(void);
void usb_device_CDC_irq_handler(void);//*

int32 usb_device_write_data_ep_pack(int32 ep, uint8 * databuf, int32 len);

//----------------------------------------------------------------------------------------------------------------------------------

uint8  current_speed = USB_SPEED_UNKNOWN;
uint32 usb_connect = 0;
int32  usb_ep0_state = EP0_IDLE;

#if 0 //v1.01f8: RXCOUNT can be up to 512 on high speed, a 64 byte buffer overflowed into the next variables
uint8 bufferCDC[64]; //max is 512
#endif
uint8 bufferCDC[512]; //v1.01f8: one full high speed bulk packet
uint32 lenCDC = 0;

//v1.01f8: set when a control request can not be handled, the setup is then answered with a STALL
static uint32 usb_ep0_stall = 0;

//v1.01f8: RAM copies of the configuration descriptors, the bulk packet size is patched for the negotiated speed
static Mass_Storage_Descriptor msc_conf_ram;
static CDC_Descriptor          cdc_conf_ram;

//v1.01f8: bulk max packet size for the negotiated speed (512 on high speed, 64 on full speed)
uint32 usb_bulk_maxp(void)
{
  return((current_speed == USB_SPEED_FULL) ? 64 : 512);
}

extern volatile uint32 msc_state;

volatile uint32 usb_set_faddr = 0;
volatile uint32 usb_faddr = 0;

volatile uint32  ep0_data_length = 0;
volatile uint8  *ep0_data_pointer;

union
{
  uint32           data[2];
  USB_Setup_Packet packet;
} usb_setup_packet;

USB_CDC_LineCoding port_line_coding = {
		.dwDTERate   = 9600,
		.bCharFormat = 0,
		.bParityType = 0,
		.bDataBits   = 8
};

volatile unsigned int port_line_coding_flag;

uint8 dtr_state = 0;
uint8 rts_state = 0;

//----------------------------------------------------------------------------------------------------------------------------------
//In original code the register is written as byte, which might be wrong since some data is shifted 8 bits to the left
//So using 32 bit register here
static void usb_phy_setup(int32 addr, int32 data, int32 len)
{
  int32 j;

  //Clear the clock bit
  *USBC_REG_CSR &= 0xFFFFFFFE;
  
  for(j=0;j<len;j++)
  {
    //set the bit address to be written
    *USBC_REG_CSR &= 0xFFFF00FF;
    *USBC_REG_CSR |= ((addr + j) << 8);
    
    //set or clear data bit
    if(data & 0x1)
    {
      *USBC_REG_CSR |= 0x00000080;
    }
    else
    {
      *USBC_REG_CSR &= 0xFFFFFF7F;
    }

    //Create some sort of clock pulse
    *USBC_REG_CSR |= 0x00000001;
    *USBC_REG_CSR &= 0xFFFFFFFE;
    
    //Next data bit
    data >>= 1;
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01l1: 1 = no fixed waits in the CH340 part (usb_host_stop after the logic analyzer: EXIT took 0.94 s; the PC finds
//the device through the interrupt anyway)
uint8 usb_device_init_fast = 0;

void usb_device_init(void)
{
    //v1.01g0: the controller goes back to device mode, a USB Host session (generator) ends here
    usb_host_forget();

    // Enable and clock the USB PHY
    *CCU_USBPHY_CFG |= (CCU_USBPHY_CFG_RST | CCU_USBPHY_CFG_GAT);

    // Enable the clock to the USB interface
    *CCU_BUS_CLK_GATE0 |= CCU_BCGR1_USBOTG_EN;

    // Lift the reset of the USB interface
    *CCU_BUS_SOFT_RST0 |= CCU_BSRR1_USBOTG_EN;

    // PHY calibration: 45 Ω regulation
    usb_phy_setup(0x0C, 0x01, 1);

    // Adjust PHY’s magnitude and rate
    usb_phy_setup(0x20, 0x14, 5);

    // Threshold adjustment disconnect
    usb_phy_setup(0x2A, 3, 2);

    // Configure FIFO base
    *SYS_CNTRL_USB_FIFO = (*SYS_CNTRL_USB_FIFO & 0xFFFFFFFC) | 0x00000001;

    // Enable pull-ups, force ID high and VBUS valid
    *USBC_REG_ISCR =
        USBC_BP_ISCR_DPDM_PULLUP_EN |
        USBC_BP_ISCR_ID_PULLUP_EN |
        USBC_BP_ISCR_FORCE_ID |
        USBC_BP_ISCR_FORCE_VBUS_VALID;

    // Use PIO mode and FIFO (disable DMA)
    *USBC_REG_VEND0 = 0x00;

    // Disable USB device and interrupts before reconfiguring
    usb_device_disable();

    // --- CH340 (CDC) mode ---
    //if ((USB_CH340 == 1) && dev_mode)
    if ((USB_CH340 == 1))
    {
        // Small delay to ensure clean disconnect before mode switch
        if(!usb_device_init_fast)     //v1.01l1
          timer0_delay(200);

        // Attach correct interrupt handler for CH340
        setup_interrupt(USB_IRQ_NUM, usb_device_CDC_irq_handler, 2);

        // Enable USB device
        usb_device_enable();

        // Wait for host detection and stabilize enumeration
        if(!usb_device_init_fast)     //v1.01l1
          timer0_delay(500);

        // (Optional) pre-init line coding or send test data
         //set_baud_rate();
         //usb_ch340_send_text("CH340 mode ready\r\n");
    }
    else
    {
        // --- MSC (Mass Storage) mode ---
        setup_interrupt(USB_IRQ_NUM, usb_device_irq_handler, 2);
        //usb_device_enable();
    }
}

/*
 void usb_device_init(void)
{
  //Enable and clock the USB PHY
  *CCU_USBPHY_CFG |= (CCU_USBPHY_CFG_RST | CCU_USBPHY_CFG_GAT);
  
  //Enable the clock to the USB interface
  *CCU_BUS_CLK_GATE0 |= CCU_BCGR1_USBOTG_EN;
  
  //Lift the reset of the USB interface
  *CCU_BUS_SOFT_RST0 |= CCU_BSRR1_USBOTG_EN;
  
  //Regulation 45 ohms
  usb_phy_setup(0x0c, 0x01, 1);

  //Adjust PHY's magnitude and rate
  usb_phy_setup(0x20, 0x14, 5);

  //Threshold adjustment disconnect
  usb_phy_setup(0x2a, 3, 2);
  
  //Configurate the FIFO base
  *SYS_CNTRL_USB_FIFO = (*SYS_CNTRL_USB_FIFO & 0xFFFFFFFC) | 0x00000001;
  
  //Enable pull up resistors and force id high and bus valid.
  *USBC_REG_ISCR = USBC_BP_ISCR_DPDM_PULLUP_EN | USBC_BP_ISCR_ID_PULLUP_EN | USBC_BP_ISCR_FORCE_ID | USBC_BP_ISCR_FORCE_VBUS_VALID;  //Original code has 0x0C00 also set (USBC_BP_ISCR_VBUS_VALID_SRC)
  
  //Set interface to pio mode and use FIFO
  *USBC_REG_VEND0 = 0x00;

  //Disable the device and it's interrupts
  usb_device_disable();
  
  //Setup the interrupt handler for the USB interface
  
  if((USB_CH340==1)&&(dev_mode)) 
    {
      setup_interrupt(USB_IRQ_NUM, usb_device_CH340_irq_handler, 2);    //for CH340
      //Wait 200ms to allow the USB interface to disconnect before switching to CH340 mode
      //Is only needed when loaded via FEL and not when booted from SD card
      timer0_delay(200);
      usb_device_enable();                                              //enable serial
            timer0_delay(1000);
      //set_baud_rate();

    }
    else setup_interrupt(USB_IRQ_NUM, usb_device_irq_handler, 2);       //for mass storage
}
 */

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01m3: the USB-Serial mode switch of the settings takes effect at once (before only after a restart: the interface
//stayed a CDC device, the PC kept the COM port): the device off, set up again for the mode in USB_CH340 without the
//fixed waits (as usb_host_stop after the logic analyzer), the serial link on only when USB_CH340 is 1. With the USB Host
//active (external generator) only the flag counts: usb_host_stop sets the mode when the host ends.
void usb_device_apply_mode(void)
{
  if(usb_host_active())
    return;

  usb_device_disable();

  if(USB_CH340 != 1)
    usb_connect = 0;     //no terminal any more (usb_CDC_send_text checks it)

  usb_CDC_line_reset();     //v1.01m4: nothing of the earlier link is left

  usb_device_init_fast = 1;
  usb_device_init();
  usb_device_init_fast = 0;

  if(USB_CH340 == 1)
  {
    usb_device_enable();
  }
}

//----------------------------------------------------------------------------------------------------------------------------------

void usb_device_enable(void)
{
  //USB Host still on (external generator selected): switch back to device mode first
  if(usb_host_active())
  {
    usb_device_init();
  }

  //Start with unknown speed
  current_speed = USB_SPEED_UNKNOWN;

  //Setup for bulk by clearing the iso bit
  *USBC_REG_PCTL &= ~USBC_BP_POWER_D_ISO_UPDATE_EN;
  
  //Enable the high speed mode
  *USBC_REG_PCTL |= USBC_BP_POWER_D_HIGH_SPEED_EN;

  //Enable the needed interrupts
  *USBC_REG_INTUSBE = USBC_BP_INTUSB_SUSPEND | USBC_BP_INTUSB_RESUME | USBC_BP_INTUSB_RESET | USBC_BP_INTUSB_DISCONNECT;
  
  //Enable the needed interrupts ch340
    //*USBC_REG_INTUSBE = USBC_BP_INTUSB_SOF | USBC_BP_INTUSB_SUSPEND | USBC_BP_INTUSB_RESUME | USBC_BP_INTUSB_RESET | USBC_BP_INTUSB_DISCONNECT;
#if 0 //v1.01f8: SOF interrupt (1000 to 8000 per second) did nothing, the EP2 send is done from the main loop
  if(USB_CH340==1) *USBC_REG_INTUSBE |= USBC_BP_INTUSB_SOF;
#endif

  //Enable EP0 interrupt
  *USBC_REG_INTTXE = 1;

  //Switch the interface on
  *USBC_REG_PCTL |= USBC_BP_POWER_D_SOFT_CONNECT;
}

//----------------------------------------------------------------------------------------------------------------------------------

void usb_device_disable(void)
{
  //Disable all miscellaneous interrupts
  *USBC_REG_INTUSBE = 0;
  
  //Disable all receive interrupts
  *USBC_REG_INTRXE = 0;

  //Disable all transmit interrupts
  *USBC_REG_INTTXE = 0;

  //Clear all pending miscellaneous interrupts
  *USBC_REG_INTUSB = 0xFF;
  
  //Clear all pending receive interrupts
  *USBC_REG_INTRX = 0xFFFF;
  
  //Clear all pending transmit interrupts
  *USBC_REG_INTTX = 0xFFFF;
  
  //Switch the interface off
  *USBC_REG_PCTL &= ~USBC_BP_POWER_D_SOFT_CONNECT;
}

//----------------------------------------------------------------------------------------------------------------------------------

/* fifo read/write */
void usb_write_to_fifo(void *FIFO, void *buffer, uint32 length)
{
    uint32 alignment = ((uint32)buffer) & 3;
    if (alignment == 0) {
        uint32 count = length / 4;
        length -= count * 4;
        while (count--) {
            (*(volatile uint32 *)FIFO) = *(uint32 *)buffer;
            buffer = (uint8*)buffer + 4;
        }
        if (length > 1) {
            (*(volatile uint16 *)FIFO) = *(uint16 *)buffer;
            buffer = (uint8*)buffer + 2;
            length -= 2;
        }
        if (length) (*(volatile uint8 *)FIFO) = *(uint8 *)buffer;
    } else if (alignment == 2) {
        uint32 count = length / 2;
        while (count--) {
            (*(volatile uint16 *)FIFO) = *(uint16 *)buffer;
            buffer = (uint8*)buffer + 2;
        }
        if (length & 1) (*(volatile uint8 *)FIFO) = *(uint8 *)buffer;
    } else {
        while (length--) {
            (*(volatile uint8 *)FIFO) = *(uint8 *)buffer;
            buffer = (uint8*)buffer + 1;
        }
    }
}

//----------------------------------------------------------------------------------------------------------------------------------

void usb_read_from_fifo(void *FIFO, void *buffer, uint32 length)
{
    uint32 alignment = ((uint32)buffer) & 3;
    if (alignment == 0) {
        uint32 count = length / 4;
        length -= count * 4;
        while (count--) {
            *(uint32 *)buffer = (*(volatile uint32 *)FIFO);
            buffer = (uint8*)buffer + 4;
        }
        if (length > 1) {
            *(uint16 *)buffer = (*(volatile uint16 *)FIFO);
            buffer = (uint8*)buffer + 2;
            length -= 2;
        }
        if (length) *(uint8 *)buffer = (*(volatile uint8 *)FIFO);
    } else if (alignment == 2) {
        uint32 count = length / 2;
        while (count--) {
            *(uint16 *)buffer = (*(volatile uint16 *)FIFO);
            buffer = (uint8*)buffer + 2;
        }
        if (length & 1) *(uint8 *)buffer = (*(volatile uint8 *)FIFO);
    } else {
        while (length--) {
            *(uint8 *)buffer = (*(volatile uint8 *)FIFO);
            buffer = (uint8*)buffer + 1;
        }
    }
}

//----------------------------------------------------------------------------------------------------------------------------------

void usb_device_stall_tx_ep(void)
{
  *USBC_REG_TXCSR |= USBC_BP_TXCSR_D_SEND_STALL;
}

//----------------------------------------------------------------------------------------------------------------------------------

void usb_device_stall_rx_ep(void)
{
  *USBC_REG_RXCSR |= USBC_BP_RXCSR_D_SEND_STALL;
}

//----------------------------------------------------------------------------------------------------------------------------------

void usb_write_ep1_data(void *buffer, uint32 length)
{
  usb_write_to_fifo((void *)USBC_REG_EPFIFO1, buffer, length);
  
  //Clear possible under run error and signal packet send
  //This bit needs to be cleared first, otherwise it fails for some reason
  *USBC_REG_TXCSR &= ~USBC_BP_TXCSR_D_UNDER_RUN;
  *USBC_REG_TXCSR |= USBC_BP_TXCSR_D_TX_READY;
}
//----------------------------------------------------------------------------------------------------------------------------------
//treba?
void usb_write_ep2_data(void *data, uint32 length)
{
    *USBC_REG_EPIND = 2; // FIX: nastavenie správneho endpointu pred zápisom
    uint8 *src = (uint8*)data;
    for (uint32 i = 0; i < length; i++)
        *USBC_REG_EPFIFO2 = src[i];

    *USBC_REG_TXCSR &= ~USBC_BP_TXCSR_D_UNDER_RUN;
    *USBC_REG_TXCSR |= USBC_BP_TXCSR_D_TX_READY;
}

//----------------------------------------------------------------------------------------------------------------------------------

void usb_device_irq_handler(void)
{
  //Reading these registers clear all the active interrupt bits, but they still need active clearing
  //So using the registers directly in the if statements does not work
  register uint32 usbirq = *USBC_REG_INTUSB;
  register uint32 txirq  = *USBC_REG_INTTX;
  register uint32 rxirq  = *USBC_REG_INTRX;
  
  //Check on a RESET interrupt
  if(usbirq & USBC_BP_INTUSB_RESET)
  {
    //Clear all pending miscellaneous interrupts
    *USBC_REG_INTUSB = 0xFF;
    
    //Clear all pending receive interrupts
    *USBC_REG_INTRX = 0xFFFF;

    //Clear all pending transmit interrupts
    *USBC_REG_INTTX = 0xFFFF;
    
    //Need to check if this needs to be this way
    usb_connect = 1;
    
    usb_ep0_state = EP0_IDLE;
    
    //Set EP0 as active one
    *USBC_REG_EPIND = 0;
    
    //Switch to default device address
    *USBC_REG_FADDR = 0;

    //v1.01f8: the speed is negotiated again after every bus reset
    current_speed = USB_SPEED_UNKNOWN;

    return;
  }

  //Check on a RESUME interrupt
  if(usbirq & USBC_BP_INTUSB_RESUME)
  {
    //Clear the interrupt
    *USBC_REG_INTUSB = USBC_BP_INTUSB_RESUME;

    //Back to connected state
    usb_connect = 1;
    usb_ep0_state = EP0_IDLE;
  }

  //Check on a SUSPEND interrupt
  if(usbirq & USBC_BP_INTUSB_SUSPEND)
  {
    //Clear the interrupt
    *USBC_REG_INTUSB = USBC_BP_INTUSB_SUSPEND;

    //No longer connected
    usb_connect = 0;
    usb_ep0_state = EP0_IDLE;
  }

  //Check on a DISCONNECT interrupt
  if(usbirq & USBC_BP_INTUSB_DISCONNECT)
  {
    //Clear the interrupt
    *USBC_REG_INTUSB = USBC_BP_INTUSB_DISCONNECT;

    //No longer connected
    usb_connect = 0;
    usb_ep0_state = EP0_IDLE;

    //Need to add code here to force the scope to go back to its normal mode???
    //Use a flag that is checked in the touch scan for the usb on/off
  }

  //Check on an EP0 interrupt
  if(txirq & USBC_INTTX_FLAG_EP0)
  {
    //Clear the interrupt
    *USBC_REG_INTTX = USBC_INTTX_FLAG_EP0;

    //When speed not previously set check what is negotiated by the host
    if(current_speed == USB_SPEED_UNKNOWN)
    {
      //Check the speed negotiated by the host
      if(*USBC_REG_PCTL & USBC_BP_POWER_D_HIGH_SPEED_FLAG)
      {
        current_speed = USB_SPEED_HIGH;
      }
      else
      {
        //Things will fail for low speed due to the end point size not being adjusted
        //Think it would also need a different device descriptor or configuration
        //Question is how big is the change it will be connected to a full speed only device
        current_speed = USB_SPEED_FULL;
      }
    }

    //Set EP0 as active one
    *USBC_REG_EPIND = 0;

    //Check if previous setup package was a set address command
    if(usb_set_faddr)
    {
      //If so set the received device address in the USB device
      *USBC_REG_FADDR = usb_faddr;

      //Only do this when requested
      usb_set_faddr = 0;
    }

    //Clear stall status if needed
    if(*USBC_REG_CSR0 & USBC_BP_CSR0_D_SENT_STALL)
    {
      //Clear the stall state. Is the only bit cleared when a 0 is written to it.
      *USBC_REG_CSR0 = 0x00;

      //Make sure system is back in idle state
      usb_ep0_state = EP0_IDLE;
    }
    else
    {
      //Clear setup end when needed
      if(*USBC_REG_CSR0 & USBC_BP_CSR0_D_SETUP_END)
      {
        //Signal setup end is serviced
        *USBC_REG_CSR0 = USBC_BP_CSR0_D_SERVICED_SETUP_END;

        //Make sure system is back in idle state
        usb_ep0_state = EP0_IDLE;
      }

      //Handle the data based on the current state
      switch(usb_ep0_state)
      {
        case EP0_IDLE:
          //Check if a packet has been received
          if(*USBC_REG_CSR0 & USBC_BP_CSR0_D_RX_PKT_READY)
          {
            //Count is only valid when receive packet ready bit is set
            //A setup packet is always 8 bytes in length
            if(*USBC_REG_COUNT0 == 8)
            {
              //Get 8 bytes of data from the FIFO into the setup packet structure
              //Using a union for alignment to 32 bits
              usb_setup_packet.data[0] = *USBC_REG_EPFIFO0;
              usb_setup_packet.data[1] = *USBC_REG_EPFIFO0;

              //Signal packet has been serviced
              *USBC_REG_CSR0 = USBC_BP_CSR0_D_SERVICED_RX_PKT_READY;

              //v1.01f8: no stall unless the request turns out to be unsupported
              usb_ep0_stall = 0;

              //Handle the packet based on the type
              switch(usb_setup_packet.packet.bRequestType & USB_TYPE_MASK)
              {
                case USB_TYPE_STANDARD:
                  switch(usb_setup_packet.packet.bRequest)
                  {
                    case USB_REQ_GET_DESCRIPTOR:
                    {
                      //No data to send yet
                      ep0_data_length = 0;
                      
                      //Handle the request based on the type of descriptor
                      switch(usb_setup_packet.packet.wValue >> 8)
                      {
                        case DEVICE_DESCRIPTOR:
                          ep0_data_length  = sizeof(USB_DeviceDescriptor);
                          ep0_data_pointer = (uint8 *)&Mass_Storage_DevDesc;
                          break;

                        case CONFIGURATION_DESCRIPTOR:
#if 0 //v1.01f8: fixed 512 byte bulk endpoints do not work on a full speed host
                          ep0_data_length  = sizeof(Mass_Storage_ConfDesc);
                          ep0_data_pointer = (uint8 *)&Mass_Storage_ConfDesc;
#endif
                          //v1.01f8: copy with the bulk packet size of the negotiated speed
                          memcpy(&msc_conf_ram, &Mass_Storage_ConfDesc, sizeof(msc_conf_ram));
                          msc_conf_ram.endpoint_descriptor[0].wMaxPacketSize = usb_bulk_maxp();
                          msc_conf_ram.endpoint_descriptor[1].wMaxPacketSize = usb_bulk_maxp();
                          ep0_data_length  = sizeof(msc_conf_ram);
                          ep0_data_pointer = (uint8 *)&msc_conf_ram;
                          break;

                        default:
                          //v1.01f8: device qualifier and other unsupported descriptors are answered with a STALL
                          usb_ep0_stall = 1;
                          break;

                        case STRING_DESCRIPTOR:
                        {
                          switch(usb_setup_packet.packet.wValue & 0xFF)
                          {
                            case 0:
                              ep0_data_length  = sizeof(StringLangID);
                              ep0_data_pointer = (uint8 *)&StringLangID;
                              break;

                            case 1:
                            case 3:
                            case 0xEE:
                              ep0_data_length  = sizeof(StringVendor);
                              ep0_data_pointer = (uint8 *)&StringVendor;
                              break;

                            case 2:
                              ep0_data_length  = sizeof(StringProduct);
                              ep0_data_pointer = (uint8 *)&StringProduct;
                              break;

                            case 4:
                              ep0_data_length  = sizeof(StringInterface);
                              ep0_data_pointer = (uint8 *)&StringInterface;
                              break;

                            default:
                              ep0_data_length  = sizeof(StringSerial);
                              ep0_data_pointer = (uint8 *)&StringSerial;
                              break;
                          }
                        }
                        break;
                      }
                      
                      //Check if there is data to send
                      if(ep0_data_length)
                      {
                        //Limit the length on what the host allows
                        if(ep0_data_length > usb_setup_packet.packet.wLength)
                        {
                          ep0_data_length = usb_setup_packet.packet.wLength;
                        }
                        
                        //Need a separate variable for checking if the data length is more then the end point FIFO size
                        uint32 length = ep0_data_length;
                        
                        //Check if more data then the FIFO can hold
                        if(length > USB_EP0_FIFO_SIZE)
                        {
                          //Limit it to the FIFO size
                          length = USB_EP0_FIFO_SIZE;
                        }
                        
                        //Write the data to the FIFO
                        usb_write_to_fifo((void *)USBC_REG_EPFIFO0, (void *)ep0_data_pointer, length);

                        //Take of the number of bytes done
                        ep0_data_length -= length;

                        //Signal a package ready to send
                        *USBC_REG_CSR0 = USBC_BP_CSR0_D_TX_PKT_READY;
                        
                        //Check if there is more data to send to the host
                        if(ep0_data_length)
                        {
                          //Point to the next bit of the data that needs to be send in the next packet
                          ep0_data_pointer += length;
                          
                          //Switch to the state to send the remainder of the data
                          usb_ep0_state = EP0_IN_DATA_PHASE;
                        }
                      }
                    }
                    break;

                    case USB_REQ_SET_ADDRESS:
                      //Signal device address needs to be set on the next interrupt
                      usb_set_faddr = 1;
                      
                      //Save the received device address to be set in the USB device
                      usb_faddr = usb_setup_packet.packet.wValue & 0x7F;
                      break;

                    case USB_REQ_SET_CONFIGURATION:
                      //This needs attention to allow for full speed host connection
                      //Need to check if the double FIFO setup is needed. The rest of the code does not make use of it for as far as I can tell
                      //For the mass storage device two endpoints are used
                      //EP1 OUT for receiving data from the host
                      //EP1 IN for sending data to the host
                    
                      //Select the end point registers used for the mass storage
                      *USBC_REG_EPIND = 1;

                      //EP OUT configuration                      
                      //Reset the end point to bulk end point and clear the FIFO
                      *USBC_REG_RXCSR = USBC_BP_RXCSR_D_CLEAR_DATA_TOGGLE | USBC_BP_RXCSR_D_FLUSH_FIFO;
                      
                      //For double buffering clear the FIFO again
                      *USBC_REG_RXCSR = USBC_BP_RXCSR_D_FLUSH_FIFO;
                        
                      //Max 512 bytes per transaction
                      //This setting is dependent on the negotiated device speed
                      //Needs extra code to cope with that
#if 0 //v1.01f8: packet size follows the negotiated speed
                      *USBC_REG_RXMAXP = 512;
#endif
                      *USBC_REG_RXMAXP = usb_bulk_maxp();
    
                      //The FIFO size is set based on 2^n * 8, so for 512 bytes it is 6
                      //As double buffering is used this bit is also set
                      *USBC_REG_RXFIFOSZ = USBC_BP_RXFIFOSZ_DPB | 6;
    
                      //The base address of the first FIFO is set to zero
                      *USBC_REG_RXFIFOAD = 0;
    
                      //EP IN configuration
                      //Reset the end point to bulk and clear the FIFO
                      *USBC_REG_TXCSR = USBC_BP_TXCSR_D_MODE | USBC_BP_TXCSR_D_CLEAR_DATA_TOGGLE | USBC_BP_TXCSR_D_FLUSH_FIFO;

                      //For double buffering clear the FIFO again
                      *USBC_REG_TXCSR = USBC_BP_TXCSR_D_FLUSH_FIFO;

                      //Max 512 bytes per transaction
                      //This setting is dependent on the negotiated device speed
                      //Needs extra code to cope with that
#if 0 //v1.01f8: packet size follows the negotiated speed
                      *USBC_REG_TXMAXP = 512;
#endif
                      *USBC_REG_TXMAXP = usb_bulk_maxp();

                      //The FIFO size is set based on 2^n * 8, so for 512 bytes it is 6
                      //As double buffering is used this bit is also set
                      *USBC_REG_TXFIFOSZ = USBC_BP_TXFIFOSZ_DPB | 6;
                      
                      //The base address of the second FIFO is set to the first free address (twice the receive FIFO size / 8)
                      *USBC_REG_TXFIFOAD = 128;

                      //Enable the endpoint interrupts
                      *USBC_REG_INTRXE |= USBC_INTRX_FLAG_EP1;
                      *USBC_REG_INTTXE |= USBC_INTTX_FLAG_EP1;
  
                      //Clear the SCSI state to wait for command
                      msc_state = MSC_WAIT_COMMAND;
  
                      //Switch back to EP0
                      *USBC_REG_EPIND = 0;

                      //Send a null packet to acknowledge configuration
                      *USBC_REG_CSR0 = USBC_BP_CSR0_D_TX_PKT_READY;
                      break;

                    case USB_REQ_CLEAR_FEATURE:
                      //Might need more filtering. Looking at tinyusb project things are done differently
                      //This is extra in the scope. Not sure if it is really needed

                      //v1.01f8: only an ENDPOINT_HALT on a data endpoint resets an endpoint (a device or interface
                      //feature with wIndex 0 wrote into the EP0 registers)
                      if(((usb_setup_packet.packet.bRequestType & 0x1F) != 0x02) || ((usb_setup_packet.packet.wIndex & 0x0F) == 0))
                      {
                        break;
                      }
                      
                      //Select the intended endpoint
                      *USBC_REG_EPIND = usb_setup_packet.packet.wIndex & 0x03;
                      
                      //Check the type of endpoint to halt
                      if(usb_setup_packet.packet.wIndex & 0x80)
                      {
                        //Transmit endpoint
                        *USBC_REG_TXCSR = USBC_BP_TXCSR_D_MODE | USBC_BP_TXCSR_D_CLEAR_DATA_TOGGLE | USBC_BP_TXCSR_D_FLUSH_FIFO;
                      }
                      else
                      {
                        //Receive endpoint
                        *USBC_REG_RXCSR = USBC_BP_RXCSR_D_CLEAR_DATA_TOGGLE | USBC_BP_RXCSR_D_FLUSH_FIFO;
                      }
                      
                      //Switch back to EP0
                      *USBC_REG_EPIND = 0;
                      break;
                  }
                  break;
                  
                case USB_TYPE_CLASS:
                  //For mass storage check if this is a max LUN request
                  if(usb_setup_packet.packet.bRequest == 0xFE)
                  {
                    //If so check if host allows for the needed data
                    if(usb_setup_packet.packet.wLength >= 1)
                    {
                      //Device has only one logical unit so send a zero
                      *(uint8 *)USBC_REG_EPFIFO0 = 0;
                      
                      //Signal data send and done with this packet
                      *USBC_REG_CSR0 = USBC_BP_CSR0_D_TX_PKT_READY;
                    }
                  }
//                  //Check if mass storage reset
//                  else if(usb_setup_packet.packet.bRequest == 0xFF)
//                  {
//                    //Mass storage reset might also be needed
//                  }
                  break;
              }

              //v1.01f8: unsupported request, answer with a STALL instead of an empty reply
              if(usb_ep0_stall)
              {
                usb_ep0_stall = 0;
                ep0_data_length = 0;
                usb_ep0_state = EP0_IDLE;
                *USBC_REG_CSR0 = USBC_BP_CSR0_D_SEND_STALL;
              }
              //Check if done with data. This is only the case when not switched to another state
              else if(usb_ep0_state == EP0_IDLE)
              {
                //Signal done with this packet
                *USBC_REG_CSR0 = USBC_BP_CSR0_D_DATA_END;
              }
            }
            else
            {
              //Signal packet has been serviced and stall the end point
              *USBC_REG_CSR0 = USBC_BP_CSR0_D_SERVICED_RX_PKT_READY | USBC_BP_CSR0_D_SEND_STALL;
            }
          }
          break;

        case EP0_IN_DATA_PHASE:
          if(ep0_data_length)
          {
            uint32 length = ep0_data_length;

            //Check if more data to send then the end point FIFO can handle
            if(ep0_data_length > USB_EP0_FIFO_SIZE)
            {
              //If so limit it to the FIFO size
              length = USB_EP0_FIFO_SIZE;
            }

            //Load the data into the FIFO
            usb_write_to_fifo((void *)USBC_REG_EPFIFO0, (void *)ep0_data_pointer, length);
            
            //Take of the data length just send
            ep0_data_length -= length;

            //Signal data packet ready to send
            *USBC_REG_CSR0 = USBC_BP_CSR0_D_TX_PKT_READY;
            
            //Check if there is more data that needs to be send
            if(ep0_data_length)
            {
              //Point to the next data to send
              ep0_data_pointer += length;
            }
            else
            {
              //Signal done with sending
              *USBC_REG_CSR0 = USBC_BP_CSR0_D_DATA_END;

              //Switch back to idle state when done
              usb_ep0_state = EP0_IDLE;
            }
          }
          break;
      }
    }
  }    

  //Check on data received for EP1
  if(rxirq & USBC_INTRX_FLAG_EP1)
  {
    //Clear the interrupt
    *USBC_REG_INTRX = USBC_INTTX_FLAG_EP1;

    //Set EP1 as active one
    *USBC_REG_EPIND = 1;

    //Check if the end point is in a stall
    if(*USBC_REG_RXCSR & USBC_BP_RXCSR_D_SENT_STALL)
    {
      //Clear the stall state
      *USBC_REG_RXCSR &= ~(USBC_BP_RXCSR_D_SENT_STALL | USBC_BP_RXCSR_D_SEND_STALL);
    }
  
    //Check if there is data to handle
    if(*USBC_REG_RXCSR & USBC_BP_RXCSR_D_RX_PKT_READY)
    {
      //Handle the received data in the mass storage code
      usb_mass_storage_out_ep_callback((void *)USBC_REG_EPFIFO1, *USBC_REG_RXCOUNT);

      //Signal done with the packet and clear possible errors
      *USBC_REG_RXCSR &= ~(USBC_BP_RXCSR_D_RX_PKT_READY | USBC_BP_RXCSR_D_OVERRUN);
    }
  }
  
  //Check on data transmitted for EP1
  if(txirq & USBC_INTTX_FLAG_EP1)
  {
    //Clear the interrupt
    *USBC_REG_INTTX = USBC_INTTX_FLAG_EP1;
    
    //Set EP1 as active one
    *USBC_REG_EPIND = 1;

    //Check if the end point is stalled
    if(*USBC_REG_TXCSR & USBC_BP_TXCSR_D_SENT_STALL)
    {
      //Clear the stall state if so
      *USBC_REG_TXCSR &= ~(USBC_BP_TXCSR_D_SENT_STALL | USBC_BP_TXCSR_D_SEND_STALL);
    }

    //Check if the FIFO is ready for more data
    if((*USBC_REG_TXCSR & USBC_BP_TXCSR_D_TX_READY) == 0)
    {
      //Have the mass storage code handle the request for data
      usb_mass_storage_in_ep_callback();
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------------------
//**************************** CH340 *****************************
//----------------------------------------------------------------------------------------------------------------------------------

//v1.01f8: the handler body keeps its old code, the wrapper below saves and restores the endpoint index, because the
//main loop now sends EP2 data (usb_CDC_in_ep_callback) and an interrupt in between switched the index to EP0
static void usb_device_CDC_irq_body(void);

void usb_device_CDC_irq_handler(void)
{
  uint8 saved_epind = *USBC_REG_EPIND;

  usb_device_CDC_irq_body();

  *USBC_REG_EPIND = saved_epind;
}

static void usb_device_CDC_irq_body(void)
{
  //Reading these registers clear all the active interrupt bits, but they still need active clearing
  //So using the registers directly in the if statements does not work
  register uint32 usbirq = *USBC_REG_INTUSB;
  register uint32 txirq  = *USBC_REG_INTTX;
  register uint32 rxirq  = *USBC_REG_INTRX;
  
  //Check on a RESET interrupt
  if(usbirq & USBC_BP_INTUSB_RESET)
  {
    //Clear all pending miscellaneous interrupts
    *USBC_REG_INTUSB = 0xFF;
    
    //Clear all pending receive interrupts
    *USBC_REG_INTRX = 0xFFFF;

    //Clear all pending transmit interrupts
    *USBC_REG_INTTX = 0xFFFF;
    
    //Need to check if this needs to be this way
    usb_connect = 1;

    //v1.01m4: a bus reset: the host sends DTR again; a clean line for the first command
    dtr_state = 0;
    rts_state = 0;
    usb_CDC_line_reset();
    
    usb_ep0_state = EP0_IDLE;
    
    //Set EP0 as active one
    *USBC_REG_EPIND = 0;
    
    //Switch to default device address
    *USBC_REG_FADDR = 0;
    
        *USBC_REG_CSR0  = USBC_BP_CSR0_D_FLUSH_FIFO; // FIX: po resete vyčisti FIFO

#if 0 //v1.01f8: with EPIND 0 these wrote the EP0 registers (TXCSR is CSR0), not EP1/EP2; SET_CONFIGURATION sets them up
        *USBC_REG_TXCSR = 0;
        *USBC_REG_RXCSR = 0;

        *USBC_REG_TXCSR |= USBC_BP_TXCSR_D_FLUSH_FIFO;
        *USBC_REG_RXCSR |= USBC_BP_RXCSR_D_FLUSH_FIFO;
#endif

    //v1.01f8: the speed is negotiated again after every bus reset
    current_speed = USB_SPEED_UNKNOWN;

    return;
  }

  //Check on a RESUME interrupt
  if(usbirq & USBC_BP_INTUSB_RESUME)
  {
    //Clear the interrupt
    *USBC_REG_INTUSB = USBC_BP_INTUSB_RESUME;
    
    //Back to connected state
    usb_connect = 1;
    usb_ep0_state = EP0_IDLE;
  }

  //Check on a SUSPEND interrupt
  if(usbirq & USBC_BP_INTUSB_SUSPEND)
  {
    //Clear the interrupt
    *USBC_REG_INTUSB = USBC_BP_INTUSB_SUSPEND;
    
    //No longer connected
    usb_connect = 0;
    usb_ep0_state = EP0_IDLE;
  }

  //Check on a DISCONNECT interrupt
  if(usbirq & USBC_BP_INTUSB_DISCONNECT)
  {
    //Clear the interrupt
    *USBC_REG_INTUSB = USBC_BP_INTUSB_DISCONNECT;

    //No longer connected
    usb_connect = 0;
    usb_ep0_state = EP0_IDLE;
    
    //Need to add code here to force the scope to go back to its normal mode???
    //Use a flag that is checked in the touch scan for the usb on/off
  }

  //Check on start of frame interrupt
  if(usbirq & USBC_BP_INTUSB_SOF)
  {
    //Clear the interrupt
    *USBC_REG_INTUSB = USBC_BP_INTUSB_SOF;
    
    //Go and see if data needs to be send on EP2
    //usb_CDC_in_ep_callback();
  }
  
  
  //Check on an EP0 interrupt
  if(txirq & USBC_INTTX_FLAG_EP0)
  {
    //Clear the interrupt
    *USBC_REG_INTTX = USBC_INTTX_FLAG_EP0;

    //When speed not previously set check what is negotiated by the host
    if(current_speed == USB_SPEED_UNKNOWN)
    {
      //Check the speed negotiated by the host
      if(*USBC_REG_PCTL & USBC_BP_POWER_D_HIGH_SPEED_FLAG)
      {
        current_speed = USB_SPEED_HIGH;
      }
      else
      {
        //Things will fail for low speed due to the end point size not being adjusted
        //Think it would also need a different device descriptor or configuration
        //Question is how big is the change it will be connected to a full speed only device
        current_speed = USB_SPEED_FULL;
      }
    }
    
    // nastavenia závislé od rýchlosti
    //uint32_t max_packet = (current_speed == USB_SPEED_HIGH) ? 512 : 64;
    //uint32_t fifo_n = (max_packet == 512) ? 6 : 3; // 2^n * 8 = FIFO bytes (n=6 -> 512B, n=3 -> 64B)
    //uint32_t rx_fifo_bytes = (1u << fifo_n) * 8u;  // RX FIFO veľkosť v bajtoch
    //uint32_t tx_fifo_base_for_ep2 = 0;
    
    //Set EP0 as active one
    *USBC_REG_EPIND = 0;
    
    //Check if previous setup package was a set address command
    if(usb_set_faddr)
    {
      //If so set the received device address in the USB device
      *USBC_REG_FADDR = usb_faddr;
      
      //Only do this when requested
      usb_set_faddr = 0;
    }

    //Clear stall status if needed
    if(*USBC_REG_CSR0 & USBC_BP_CSR0_D_SENT_STALL)
    {
      //Clear the stall state. Is the only bit cleared when a 0 is written to it.
      *USBC_REG_CSR0 = 0x00;

      //Make sure system is back in idle state
      usb_ep0_state = EP0_IDLE;
    }
    else
    {
      //Clear setup end when needed
      if(*USBC_REG_CSR0 & USBC_BP_CSR0_D_SETUP_END)
      {
        //Signal setup end is serviced
        *USBC_REG_CSR0 = USBC_BP_CSR0_D_SERVICED_SETUP_END;

        //Make sure system is back in idle state
        usb_ep0_state = EP0_IDLE;
      }

      //Handle the data based on the current state
      switch(usb_ep0_state)
      {
        case EP0_IDLE:
          //Check if a packet has been received
          if(*USBC_REG_CSR0 & USBC_BP_CSR0_D_RX_PKT_READY)
          {   
            //Count is only valid when receive packet ready bit is set
            //A setup packet is always 8 bytes in length
            if(*USBC_REG_COUNT0 == 8)
            {
              //Get 8 bytes of data from the FIFO into the setup packet structure
              //Using a union for alignment to 32 bits
              usb_setup_packet.data[0] = *USBC_REG_EPFIFO0;
              usb_setup_packet.data[1] = *USBC_REG_EPFIFO0;
              
              //Signal packet has been serviced
              *USBC_REG_CSR0 = USBC_BP_CSR0_D_SERVICED_RX_PKT_READY;
              
              //No data to send yet
              ep0_data_length = 0;

              //v1.01f8: no stall unless the request turns out to be unsupported
              usb_ep0_stall = 0;
              
              //Handle the packet based on the type
              switch(usb_setup_packet.packet.bRequestType & USB_TYPE_MASK)
              {
                case USB_TYPE_STANDARD:
                  switch(usb_setup_packet.packet.bRequest)
                  {
                    case USB_REQ_GET_DESCRIPTOR:
                    {
                      //Handle the request based on the type of descriptor
                      switch(usb_setup_packet.packet.wValue >> 8)
                      {
                        case DEVICE_DESCRIPTOR:
                          ep0_data_length  = sizeof(USB_DeviceDescriptor);
                          ep0_data_pointer = (uint8 *)&CDC_DevDesc;
                          break;

                        case CONFIGURATION_DESCRIPTOR:
#if 0 //v1.01f8: fixed 512 byte bulk endpoints do not work on a full speed host
                          ep0_data_length  = sizeof(CDC_ConfDesc);
                          ep0_data_pointer = (uint8 *)&CDC_ConfDesc;
#endif
                          //v1.01f8: copy with the bulk packet size of the negotiated speed
                          memcpy(&cdc_conf_ram, &CDC_ConfDesc, sizeof(cdc_conf_ram));
                          cdc_conf_ram.endpoint_descriptor[0].wMaxPacketSize = usb_bulk_maxp();
                          cdc_conf_ram.endpoint_descriptor[1].wMaxPacketSize = usb_bulk_maxp();
                          ep0_data_length  = sizeof(cdc_conf_ram);
                          ep0_data_pointer = (uint8 *)&cdc_conf_ram;
                          break;

                        default:
                          //v1.01f8: device qualifier and other unsupported descriptors are answered with a STALL
                          usb_ep0_stall = 1;
                          break;
                                    
                        case STRING_DESCRIPTOR:
                        {
                          switch(usb_setup_packet.packet.wValue & 0xFF)
                          {
                            case 0:
                              ep0_data_length  = sizeof(StringLangID);
                              ep0_data_pointer = (uint8 *)&StringLangID;
                              break;

                            case 1: // Vendor
                              ep0_data_length  = sizeof(str_vendor);
                              ep0_data_pointer = (uint8 *)&str_vendor;
                              break;
                              
                            case 2: // Product
                              ep0_data_length  = sizeof(str_ret); 
                              ep0_data_pointer = (uint8 *)&str_ret;
                              break;
                              
                            case 3: // Serial
                              ep0_data_length  = sizeof(str_isernum); 
                              ep0_data_pointer = (uint8 *)&str_isernum;
                              break;
                              
                            case 4: // Configuration
                              ep0_data_length  = sizeof(str_config); 
                              ep0_data_pointer = (uint8 *)&str_config;
                              break;
                              
                            case 5: // Interface 1
                              ep0_data_length  = sizeof(str_interface1);
                              ep0_data_pointer = (uint8 *)&str_interface1;
                              break;
                            
                            case 6: // Interface 2
                              ep0_data_length  = sizeof(str_interface2); //n
                              ep0_data_pointer = (uint8 *)&str_interface2;
                              break;  
                              
                            case 0xEE:
                              // if you implement MS OS descriptor, return its index; else return vendor or lang id
                              ep0_data_length  = sizeof(StringLangID);
                              ep0_data_pointer = (uint8 *)&StringLangID;
                              break;
                            
                            default:
                              ep0_data_length  = sizeof(str_isernum); //n
                              ep0_data_pointer = (uint8 *)&str_isernum;  
                              break;
                          }
                        }
                        break;
                      }
                    }
                    break;

                    case USB_REQ_SET_ADDRESS:
                      //Signal device address needs to be set on the next interrupt
                      usb_set_faddr = 1;
                      
                      //Save the received device address to be set in the USB device
                      usb_faddr = usb_setup_packet.packet.wValue & 0x7F;
                      break;

                    case USB_REQ_SET_CONFIGURATION:
                      usb_CDC_line_reset();     //v1.01m4: configured again: a clean line for the first command

                      //This needs attention to allow for full speed host connection
                      //Need to check if the double FIFO setup is needed. The rest of the code does not make use of it for as far as I can tell
                      //For the CDC device three endpoints are used
                      //EP1 IN  for interrupt handling
                      //EP2 OUT for receiving data from the host
                      //EP2 IN  for sending data to the host
                    
                      //Select the interrupt end point registers used for the CH340
                      *USBC_REG_EPIND = 1;
                      
                      //EP IN configuration
                      //Reset the end point to bulk and clear the FIFO
                      *USBC_REG_TXCSR = USBC_BP_TXCSR_D_MODE | USBC_BP_TXCSR_D_CLEAR_DATA_TOGGLE | USBC_BP_TXCSR_D_FLUSH_FIFO;

                      //For double buffering clear the FIFO again
                      *USBC_REG_TXCSR = USBC_BP_TXCSR_D_FLUSH_FIFO;

                      //Max 8 bytes per transaction
                      //This setting is dependent on the negotiated device speed
                      //Needs extra code to cope with that
                      //*USBC_REG_TXMAXP = 8;
                      *USBC_REG_TXMAXP = CDC_INTR_MAX_PACKET;

                      //The FIFO size is set based on 2^n * 8, so for 512 bytes it is 6
                      //As double buffering is used this bit is also set
                      *USBC_REG_TXFIFOSZ = USBC_BP_TXFIFOSZ_DPB | 3;  // 64B for EP1 interrupt
                      
                      //The base address of the third FIFO is set to the first free address
                      *USBC_REG_TXFIFOAD = 256;

                      //Enable the endpoint interrupts
                      *USBC_REG_INTTXE |= USBC_INTTX_FLAG_EP1;
                      
                      //Select the data end point registers used for the CH340
                      *USBC_REG_EPIND = 2;

                      //EP OUT configuration                      
                      //Reset the end point to bulk end point and clear the FIFO
                      *USBC_REG_RXCSR = USBC_BP_RXCSR_D_CLEAR_DATA_TOGGLE | USBC_BP_RXCSR_D_FLUSH_FIFO;
                      
                      //For double buffering clear the FIFO again
                      *USBC_REG_RXCSR = USBC_BP_RXCSR_D_FLUSH_FIFO;
                        
                      //Max 512 bytes per transaction
                      //This setting is dependent on the negotiated device speed
                      //Needs extra code to cope with that
#if 0 //v1.01f8: packet size follows the negotiated speed
                      *USBC_REG_RXMAXP = CDC_BULK_MAX_PACKET;
#endif
                      *USBC_REG_RXMAXP = usb_bulk_maxp();
                      //*USBC_REG_RXMAXP = max_packet;
    
                      //The FIFO size is set based on 2^n * 8, so for 512 bytes it is 6
                      //As double buffering is used this bit is also set
                      *USBC_REG_RXFIFOSZ = USBC_BP_RXFIFOSZ_DPB | 6;
                      // nastav RX FIFO size podľa vyjednanej veľkosti
                      //*USBC_REG_RXFIFOSZ = USBC_BP_RXFIFOSZ_DPB | fifo_n;
    
                      //The base address of the first FIFO is set to zero
                      *USBC_REG_RXFIFOAD = 0; // RX on address 0
                      
                      // vypočítaj základ pre TX FIFO (RX zaberie rx_fifo_bytes)
                      // register očakáva adresu v jednotkách 8B (?) - ak používaš bytes, zachovaj pôvodné konvencie v driveri
                      //tx_fifo_base_for_ep2 = rx_fifo_bytes; // jednoduché rozmiestnenie pamäte za RX

                      //EP IN configuration
                      //Reset the end point to bulk and clear the FIFO
                      *USBC_REG_TXCSR = USBC_BP_TXCSR_D_MODE | USBC_BP_TXCSR_D_CLEAR_DATA_TOGGLE | USBC_BP_TXCSR_D_FLUSH_FIFO;

                      //For double buffering clear the FIFO again
                      *USBC_REG_TXCSR = USBC_BP_TXCSR_D_FLUSH_FIFO;

                      //Max 512 bytes per transaction
                      //This setting is dependent on the negotiated device speed
                      //Needs extra code to cope with that
#if 0 //v1.01f8: packet size follows the negotiated speed
                      *USBC_REG_TXMAXP = CDC_BULK_MAX_PACKET;
#endif
                      *USBC_REG_TXMAXP = usb_bulk_maxp();
                     //*USBC_REG_TXMAXP = max_packet;

                      //The FIFO size is set based on 2^n * 8, so for 512 bytes it is 6
                      //As double buffering is used this bit is also set
                      *USBC_REG_TXFIFOSZ = USBC_BP_TXFIFOSZ_DPB | 6;
                                            
                      // nastaviť TX FIFO velkost rovnakú ako RX (alebo inak, podľa potreby)
                      //*USBC_REG_TXFIFOSZ = USBC_BP_TXFIFOSZ_DPB | fifo_n;
                      //*USBC_REG_TXFIFOAD = tx_fifo_base_for_ep2; // posuň TX za RX blok
                      
                      //The base address of the second FIFO is set to the first free address (twice the receive FIFO size / 8)
                      *USBC_REG_TXFIFOAD = 512;

                      //Enable the endpoint interrupts
                      *USBC_REG_INTRXE |= USBC_INTRX_FLAG_EP2;
                      *USBC_REG_INTTXE |= USBC_INTTX_FLAG_EP2;
  
                      //Switch back to EP0
                      *USBC_REG_EPIND = 0;

                      //Send a null packet to acknowledge configuration
                      *USBC_REG_CSR0 = USBC_BP_CSR0_D_TX_PKT_READY;
  
                      break;

                    case USB_REQ_CLEAR_FEATURE:
                      //Might need more filtering. Looking at tinyusb project things are done differently
                      //This is extra in the scope. Not sure if it is really needed

                      //v1.01f8: only an ENDPOINT_HALT on a data endpoint resets an endpoint (a device or interface
                      //feature with wIndex 0 wrote into the EP0 registers)
                      if(((usb_setup_packet.packet.bRequestType & 0x1F) != 0x02) || ((usb_setup_packet.packet.wIndex & 0x0F) == 0))
                      {
                        break;
                      }
                      
                      //Select the intended endpoint
                      *USBC_REG_EPIND = usb_setup_packet.packet.wIndex & 0x03;
                      
                      //Check the type of endpoint to halt
                      if(usb_setup_packet.packet.wIndex & 0x80)
                      {
                        //Transmit endpoint
                        *USBC_REG_TXCSR = USBC_BP_TXCSR_D_MODE | USBC_BP_TXCSR_D_CLEAR_DATA_TOGGLE | USBC_BP_TXCSR_D_FLUSH_FIFO;
                      }
                      else
                      {
                        //Receive endpoint
                        *USBC_REG_RXCSR = USBC_BP_RXCSR_D_CLEAR_DATA_TOGGLE | USBC_BP_RXCSR_D_FLUSH_FIFO;
                      }
                      
                      //Switch back to EP0
                      *USBC_REG_EPIND = 0;
                      break;
                  } //end switch(usb_setup_packet.packet.bRequest)
                  break;

//********************************************************************************************************
                  case USB_TYPE_CLASS:   
                    // CDC: SET_LINE_CODING
                    if (usb_setup_packet.packet.bRequest == 0x20) 
                      {  
                        usb_ep0_state = EP0_OUT_DATA_PHASE;
                        //usb_cdc_set_line_coding(); 
                        //*USBC_REG_CSR0 = USBC_BP_CSR0_D_SERVICED_RX_PKT_READY;     
                        //*USBC_REG_CSR0 = USBC_BP_CSR0_D_DATA_END;
                        //usb_ep0_state = EP0_IDLE;
                        break;
                      }
                    
                    // CDC: GET_LINE_CODING 
                    if(usb_setup_packet.packet.bRequest == 0x21)
                    {
                      usb_cdc_get_line_coding();
                      break;
                    } 
                    
                    // CDC: SET_CONTROL_LINE_STATE
                    if (usb_setup_packet.packet.bRequest == 0x22) 
                    {  
                      usb_cdc_set_control_line_state(usb_setup_packet.packet.wValue);
                      // Signal status stage (ACK) - host očakáva status stage -> posielame DATA END
                      *USBC_REG_CSR0 = USBC_BP_CSR0_D_DATA_END;
                      usb_ep0_state = EP0_IDLE;
                      break;
                    }  

                break; 
                
//**********************************************************************************************************
                  
                case USB_TYPE_VENDOR:
                  //For mass storage check if this is a max LUN request
                  if(usb_setup_packet.packet.bRequest == 0x5F)
                  {
                    ep0_data_length  = sizeof(vendorVersion);
                    ep0_data_pointer = (uint8 *)&vendorVersion;
                  }
                  else if(usb_setup_packet.packet.bRequest == 0x95)
                  {
                    if(usb_setup_packet.packet.wValue == 0x2518)
                    {
                      ep0_data_length  = sizeof(vendorAttach);
                      ep0_data_pointer = (uint8 *)&vendorAttach;
                    }
                    else if((usb_setup_packet.packet.wValue == 0x0706) || (usb_setup_packet.packet.wValue == 0x0005))
                    {
                      ep0_data_length  = sizeof(vendorStatus);
                      ep0_data_pointer = (uint8 *)&vendorStatus;
                    }
                  }
                  break;
              } //end switch(usb_setup_packet.packet.bRequestType & USB_TYPE_MASK)
            
              //Check if there is data to send
              if(ep0_data_length)
              {
                //Limit the length on what the host allows
                if(ep0_data_length > usb_setup_packet.packet.wLength)
                {
                  ep0_data_length = usb_setup_packet.packet.wLength;
                }

                //Need a separate variable for checking if the data length is more then the end point FIFO size
                uint32 length = ep0_data_length;

                //Check if more data then the FIFO can hold
                if(length > USB_EP0_FIFO_SIZE)
                {
                  //Limit it to the FIFO size
                  length = USB_EP0_FIFO_SIZE;
                }

                //Write the data to the FIFO
                usb_write_to_fifo((void *)USBC_REG_EPFIFO0, (void *)ep0_data_pointer, length);

                //Take of the number of bytes done
                ep0_data_length -= length;

                //Signal a package ready to send
                *USBC_REG_CSR0 = USBC_BP_CSR0_D_TX_PKT_READY;

                //Check if there is more data to send to the host
                if(ep0_data_length)
                {
                  //Point to the next bit of the data that needs to be send in the next packet
                  ep0_data_pointer += length;

                  //Switch to the state to send the remainder of the data
                  usb_ep0_state = EP0_IN_DATA_PHASE;
                }
              }

              //v1.01f8: unsupported request, answer with a STALL instead of an empty reply
              if(usb_ep0_stall)
              {
                usb_ep0_stall = 0;
                ep0_data_length = 0;
                usb_ep0_state = EP0_IDLE;
                *USBC_REG_CSR0 = USBC_BP_CSR0_D_SEND_STALL;
              }
              //Check if done with data. This is only the case when not switched to another state
              else if(usb_ep0_state == EP0_IDLE)
              {
                //Signal done with this packet
                *USBC_REG_CSR0 = USBC_BP_CSR0_D_DATA_END;
              }
            }
            else
            {
              //Signal packet has been serviced and stall the end point
              *USBC_REG_CSR0 = USBC_BP_CSR0_D_SERVICED_RX_PKT_READY | USBC_BP_CSR0_D_SEND_STALL;
            }
          }
          break;

        case EP0_OUT_DATA_PHASE:
          usb_cdc_set_line_coding();  
          break;
                
        case EP0_IN_DATA_PHASE:
          if(ep0_data_length)
          {
            uint32 length = ep0_data_length;

            //Check if more data to send then the end point FIFO can handle
            if(ep0_data_length > USB_EP0_FIFO_SIZE)
            {
              //If so limit it to the FIFO size
              length = USB_EP0_FIFO_SIZE;
            }

            //Load the data into the FIFO
            usb_write_to_fifo((void *)USBC_REG_EPFIFO0, (void *)ep0_data_pointer, length);
            
            //Take of the data length just send
            ep0_data_length -= length;

            //Signal data packet ready to send
            *USBC_REG_CSR0 = USBC_BP_CSR0_D_TX_PKT_READY;
            
            //Check if there is more data that needs to be send
            if(ep0_data_length)
            {
              //Point to the next data to send
              ep0_data_pointer += length;
            }
            else
            {
              //Signal done with sending
              *USBC_REG_CSR0 = USBC_BP_CSR0_D_DATA_END;

              //Switch back to idle state when done
              usb_ep0_state = EP0_IDLE;
            }
          }
          break;
          

      }
    }
  }    

  //Check on data received for EP2
  if(rxirq & USBC_INTRX_FLAG_EP2)
  {
    //Clear the interrupt
    *USBC_REG_INTRX = USBC_INTRX_FLAG_EP2;//*USBC_REG_INTRX = USBC_INTTX_FLAG_EP2;

    //Set EP2 as active one
    *USBC_REG_EPIND = 2;

    //Check if the end point is in a stall
    if(*USBC_REG_RXCSR & USBC_BP_RXCSR_D_SENT_STALL)
    {
      //Clear the stall state
      *USBC_REG_RXCSR &= ~(USBC_BP_RXCSR_D_SENT_STALL | USBC_BP_RXCSR_D_SEND_STALL);
    }
  
    //Check if there is data to handle
    if(*USBC_REG_RXCSR & USBC_BP_RXCSR_D_RX_PKT_READY)
    {
      //Handle the received data in the ch340 code
      //usb_ch340_out_ep_callback((void *)USBC_REG_EPFIFO2, *USBC_REG_RXCOUNT);
      //-------------------------------
      //uint32 len = *USBC_REG_RXCOUNT; // počet prijatých bajtov
      //uint8 buffer[64]; //max is 512
      lenCDC = *USBC_REG_RXCOUNT; // počet prijatých bajtov

      //v1.01f8: never more than the buffer holds
      if(lenCDC > sizeof(bufferCDC))
      {
        lenCDC = sizeof(bufferCDC);
      }

      // Prečítaj dáta z FIFO
      usb_read_from_fifo((void *)USBC_REG_EPFIFO2, bufferCDC, lenCDC);
      //usb_CDC_out_ep_callback(buffer, len);
      //usb_CDC_receive_callback(buffer, len);

#if 0 //v1.01f8: the commands wrote to the SD card, changed the display font and waited for the host inside the interrupt
      usb_CDC_receive_callback();
#endif
      //v1.01f8: only store the bytes, usb_CDC_service() handles them in the main loop
      usb_CDC_out_ep_callback(bufferCDC, (int)lenCDC);


      
      //-----------------------------------------

      //Signal done with the packet and clear possible errors
      *USBC_REG_RXCSR &= ~(USBC_BP_RXCSR_D_RX_PKT_READY | USBC_BP_RXCSR_D_OVERRUN);
    }
  }
  
  //Check on data transmitted for EP2
  if(txirq & USBC_INTTX_FLAG_EP2)
  {
    //Clear the interrupt
    *USBC_REG_INTTX = USBC_INTTX_FLAG_EP2;
    
    //Set EP2 as active one
    *USBC_REG_EPIND = 2;

    //Check if the end point is stalled
    if(*USBC_REG_TXCSR & USBC_BP_TXCSR_D_SENT_STALL)
    {
      //Clear the stall state if so
      *USBC_REG_TXCSR &= ~(USBC_BP_TXCSR_D_SENT_STALL | USBC_BP_TXCSR_D_SEND_STALL);
    }

    //Check if the FIFO is ready for more data
    if((*USBC_REG_TXCSR & USBC_BP_TXCSR_D_TX_READY) == 0)
    {
      //Have the CDC code handle the request for data
      //usb_CDC_in_ep_callback();

    }
  }
}
//******************************************************************************************


//static uint16 lcd_y = 70;
//static uint16 lcd_y2 = 70;
char line[128];

// extern alebo definícia štruktúry (ak nie je v .h)
#define RX_BUFFER_SIZE 320      //remote control: room for a "#FWBUF" line with 128 data bytes as hex
static char rx_buffer[RX_BUFFER_SIZE];
static uint32 rx_index = 0;

extern sysparam SysParam;

uint32 a = 310;
uint32 b = 320;
uint32 c = 70;
uint32 d = 50;
uint32 e = 1000;
uint32 f = 3000;

uint32 g = 0;
uint32 h = 70;
//uint32 i = 50;
uint32 i_val = 50;   //v1.01f8: the 'i' command value (a global named i is not possible, the old loop counter i took it)
uint32 j = 182;
uint32 k = 20;


#if 0 //v1.01f8: ran inside the USB interrupt (SD write, display font and colour change, waiting for the host); the local
      //char c and the loop counter i hid the globals c and i. Replaced by usb_CDC_service() in the main loop
//void usb_CDC_receive_callback(uint8 *data, uint32 len)
void usb_CDC_receive_callback(void)
{
     
    display_set_font(&font_2);
    display_set_fg_color(WHITE_COLOR);
    
    *USBC_REG_INTTXE &= ~USBC_INTTX_FLAG_EP2;
    *USBC_REG_INTTX = USBC_INTTX_FLAG_EP2;
    

    for (uint32 i = 0; i < lenCDC; i++)
    {
        char c = bufferCDC[i];

if (c == '\n' || c == '\r')
    {
        rx_buffer[rx_index] = 0;

        // ----------------------------------------------------
        // 1) ENTER BEZ TEXTU → VYPÍŠ VŠETKY PREMENNÉ
        // ----------------------------------------------------
        if (rx_index == 0)
        {
            usb_CDC_send_text("#Aktualne hodnoty: \n");

            usb_send_uint("a: ", a);
            usb_send_uint("b: ", b);
            usb_send_uint("c: ", c);
            usb_send_uint("d: ", d);
            usb_send_uint("e: ", e);
            usb_send_uint("f: ", f);
            usb_send_uint("g: ", g);
            usb_send_uint("h: ", h);
            usb_send_uint("i: ", i);
            usb_send_uint("j: ", j);
            usb_send_uint("k: ", k);

            usb_CDC_send_text("#DONE\n");   // ← odpoveď na ktorú si chcel reagovať „received“
            
            //fpgasettings.totalsamples = f;
            usb_CDC_in_ep_callback();

            rx_index = 0;
            continue;
        }
    // ----------------------------------------------------
        // ----------------------------------------------------
        // 1b) PRIKAZ 'p' -> pozadavka na odfotenie obrazovky
        // ----------------------------------------------------
        if (rx_index == 1 && rx_buffer[0] == 'p')
        {
            take_foto_request = 1;

            usb_CDC_send_text("#FOTO\n");
            usb_CDC_send_text("#END\n");

            usb_CDC_in_ep_callback();

            rx_index = 0;
            continue;
        }
        // ----------------------------------------------------
        // 2) príkazy typu a999 b123456 e555555
        // ----------------------------------------------------
        if (rx_buffer[0] >= 'a' && rx_buffer[0] <= 'k')
        {
            char ch = rx_buffer[0];
            uint32_t val = my_atoul(&rx_buffer[1]);

            switch (ch)
            {
                case 'a': a = val; break;
                case 'b': b = val; break;
                case 'c': c = val; break;
                case 'd': d = val; break;
                case 'e': e = val; break;
                case 'f': f = val; fpgasettings.totalsamples = f; break;
                case 'g': g = val; scopesettings.ACQ_trace = g; break;
                case 'h': h = val; break;
                case 'i': i = val; break;
                case 'j': j = val; break;
                case 'k': k = val; break;
            }
            
                       // extern uint32 a,b,c,d,e,f;
      if (e==1) {scope_save_view_item_file(scope_picture_view_type()); e=0;}

            usb_CDC_send_text("#value: ");
            usb_CDC_send_text(rx_buffer);
            usb_CDC_send_text("\n");
            usb_CDC_send_text("#END\n");   // <- tu je tvoj požadovaný reťazec

            usb_CDC_in_ep_callback();
            
            rx_index = 0;
            continue;
        }

        // ----------------------------------------------------
        // 3) neznámy príkaz
        // ----------------------------------------------------
        usb_CDC_send_text("#ERR\n#END\n");
        usb_CDC_in_ep_callback();

        rx_index = 0;
        continue;
    }

    // bežný znak
   if (rx_index < sizeof(rx_buffer) - 1)
      rx_buffer[rx_index++] = c;
}

        
    

    

    
    *USBC_REG_INTTXE |= USBC_INTTX_FLAG_EP2;
    
    

    //usb_CDC_in_ep_callback();
}
#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01f8: CDC command handling in the main loop. The interrupt only stores the received bytes in usb_rx
//(usb_CDC_out_ep_callback), here they are taken out and the same commands as before are executed:
//  empty line  -> list of the values a..k, "#DONE"
//  p           -> screen picture (take_foto_service), "#FOTO" "#END"
//  a..k<value> -> set the value ("f" record length, "g" ACQ trace, "e1" save a picture), "#value: ..." "#END"
//  other       -> "#ERR" "#END"

void usb_CDC_service(void)
{
  int16 rx;

  //Remote control: this function is also called from the touch panel poll (menus), and a command
  //handler can end up there. No nesting: the line being handled is still in rx_buffer.
  static uint8 busy = 0;
  static uint8 last_was_cr = 0;

  if(busy)
    return;

  busy = 1;

  //v1.01g0: in USB Host mode (generator on the scope's USB) only the host is looked after
  if(usb_host_active())
  {
    usb_host_poll();
    glog_tick();   //v1.01g2: generator log file now and then
    busy = 0;
    return;
  }

  //Only in the serial mode
  if(USB_CH340 != 1)
  {
    busy = 0;
    return;
  }

  //v1.01m4: a new start of the link (usb_CDC_line_reset): the half line of before dropped
  if(usb_cdc_rx_reset_req)
  {
    usb_cdc_rx_reset_req = 0;
    rx_index = 0;
  }

  //v1.01m4: "#READY" once when the PC opens the port (DTR), as the updater v0.06m (for the PC application)
  {
    static uint8 ready_sent = 0;

    uint32 open = usb_connect && (dtr_state || rts_state);     //the port opened (not only the bus reset)

    //Remote control: not while the scope presents itself as another instrument ("#IDN,RIGOL")
    if(open && !ready_sent && !remote_quiet())
    {
      timer0_delay(50);     //the PC is ready to read
      usb_CDC_send_text("#READY DSO1013D-scope " VERSION_STRING "\n");
      usb_CDC_in_ep_callback();
    }

    ready_sent = open ? 1 : 0;
  }

  //Handle all the bytes that came in since the last call
  while((rx = CDCReceive()) >= 0)
  {
    char ch_in = (char)rx;

    //v1.01m4: control characters other than CR / LF are not part of a command
    if(((uint8)ch_in < 0x20) && (ch_in != '\n') && (ch_in != '\r'))
      continue;

    if((ch_in == '\n') || (ch_in == '\r'))
    {
      //Remote control: the LF of a CR LF line end is not a second, empty line
      if((ch_in == '\n') && last_was_cr)
      {
        last_was_cr = 0;
        continue;
      }

      last_was_cr = (ch_in == '\r');

      rx_buffer[rx_index] = 0;

      //Remote control: '#' commands and SCPI
      if(remote_is_command(rx_buffer))
      {
        rx_index = 0;
        remote_execute(rx_buffer);
        continue;
      }

      //1) Empty line: list all the values
      if(rx_index == 0)
      {
        usb_CDC_send_text("#Aktualne hodnoty: \n");

        usb_send_uint("a: ", a);
        usb_send_uint("b: ", b);
        usb_send_uint("c: ", c);
        usb_send_uint("d: ", d);
        usb_send_uint("e: ", e);
        usb_send_uint("f: ", f);
        usb_send_uint("g: ", g);
        usb_send_uint("h: ", h);
        usb_send_uint("i: ", i_val);
        usb_send_uint("j: ", j);
        usb_send_uint("k: ", k);

        usb_CDC_send_text("#DONE\n");

        usb_CDC_in_ep_callback();
      }
      //1b) 'p': screen picture
      else if((rx_index == 1) && (rx_buffer[0] == 'p'))
      {
#if 0 //v1.01f9: the screen is copied in the interrupt, usb_screenshot_service writes the file and answers
        take_foto_request = 1;

        usb_CDC_send_text("#FOTO\n");
        usb_CDC_send_text("#END\n");

        usb_CDC_in_ep_callback();
#endif
      }
      //2) Commands like a999 b123456 e555555
      else if((rx_buffer[0] >= 'a') && (rx_buffer[0] <= 'k'))
      {
        uint32 val = my_atoul(&rx_buffer[1]);

        switch(rx_buffer[0])
        {
          case 'a': a = val; break;
          case 'b': b = val; break;
          case 'c': c = val; break;
          case 'd': d = val; break;
          case 'e': e = val; break;
          case 'f': f = val; fpgasettings.totalsamples = f; break;
          case 'g': g = val; scopesettings.ACQ_trace = g; break;
          case 'h': h = val; break;
          case 'i': i_val = val; break;
          case 'j': j = val; break;
          case 'k': k = val; break;
        }

        //Save a picture on request (now outside the interrupt)
        if(e == 1)
        {
          scope_save_view_item_file(scope_picture_view_type());
          e = 0;
        }

        usb_CDC_send_text("#value: ");
        usb_CDC_send_text(rx_buffer);
        usb_CDC_send_text("\n");
        usb_CDC_send_text("#END\n");

        usb_CDC_in_ep_callback();
      }
      //3) Unknown command
      else
      {
        usb_CDC_send_text("#ERR\n#END\n");
        usb_CDC_in_ep_callback();
      }

      rx_index = 0;
    }
    else
    {
      last_was_cr = 0;

      if(rx_index < (sizeof(rx_buffer) - 1))
      {
        //Normal character
        rx_buffer[rx_index++] = ch_in;
      }
    }
  }

  //A picture requested with 'p' is taken here, outside the interrupt
#if 0 //v1.01f9
  take_foto_service();
#endif
  //v1.01f9: the screen copied in the interrupt is written to \picture
  usb_screenshot_service();

  busy = 0;
}

//***************************************************************************
// jednoduchá funkcia na prevod bajtu na hex znaky
char nibble_to_hex(uint8 nibble)
{
    if(nibble < 10) return '0' + nibble;
    return 'A' + (nibble - 10);
}

//***************************************************************************

//--------------------------------------------------------------------
//  Odosielanie textu do USB CDC bufferu (neblokujúco, bez priameho TX)
//--------------------------------------------------------------------
    
    //usb_disable_tx_irq();   // 🚫 zabráni prerušeniu TX
    //*USBC_REG_INTTXE &= ~USBC_INTTX_FLAG_EP1;

void usb_CDC_send_text(const char *text)
{
    if (!usb_connect || !text)
        return;

     //uint32 len = 200;

     uint32 len = 0;
    const char *p = text; //usb_CDC_send_text1

    // zisti dĺžku textu
    while (*p && len < sizeof(usb_tx)) { len++; p++; }

    // koľko voľného miesta v TX buffri
    uint32 free_space = circular_buffer_free(usb_tx_in_idx, usb_tx_out_idx, sizeof(usb_tx));
    
    //display_decimal(400,lcd_y2, free_space );
    //lcd_y2 += 10;
#if 0 //v1.01f8: a text that did not fit was cut off; now the buffer is sent first (usb_CDC_send_data)
    if (len > free_space)
        len = free_space; // orez, ak by sa nezmestil celý text

 
    for (uint32 i = 0; i < len; i++)
    {
        usb_tx[usb_tx_in_idx++] = (uint8)text[i];
        usb_tx_in_idx %= sizeof(usb_tx);
    }
#endif
    (void)free_space;

    usb_CDC_send_data((uint8 *)text, len);

    // teraz buffer čaká na manuálne zavolanie usb_CDC_in_ep_callback()
}


    //*USBC_REG_INTTXE |= USBC_INTTX_FLAG_EP1;

    //NEPOSIELAJ hneď — odoslanie spraví nadradená logika (napr. po #WAV2,3)
//}


//--------------------------------------------------------------------
//  Odosielanie binárnych dát do USB CDC bufferu (neblokujúco)
//--------------------------------------------------------------------
void usb_CDC_send_data(uint8 *data, uint32 length)
{
    if (!usb_connect || !data || length == 0)
        return;
    //*USBC_REG_INTTXE &= ~USBC_INTTX_FLAG_EP1;

    for (uint32 i = 0; i < length; i++)
    {
        // čakaj, ak nie je voľné miesto
#if 0 //v1.01f8: waited forever, nothing emptied the buffer
        while (circular_buffer_free(usb_tx_in_idx, usb_tx_out_idx, sizeof(usb_tx)) == 0)
        {
            //usb_CDC_in_ep_callback();
        }
#endif
        //v1.01f8: buffer full, send it now (usb_CDC_in_ep_callback drops the data when the host does not read it)
        if(circular_buffer_free(usb_tx_in_idx, usb_tx_out_idx, sizeof(usb_tx)) == 0)
        {
            usb_CDC_in_ep_callback();
        }

        //v1.01f8: index wrapped before it is stored, the old ++ then % showed the size as index for a moment
        usb_tx[usb_tx_in_idx] = data[i];
        usb_tx_in_idx = (usb_tx_in_idx + 1) % sizeof(usb_tx);
    }

    //  NEPOSIELAJ hneď, len naplň buffer
      // *USBC_REG_INTTXE |= USBC_INTTX_FLAG_EP1;
}




//=====================================================================================================
// CDC: SET_LINE_CODING (0x20)
// prijíma 7 bajtov od hosta (baud rate, stop bits, parity, data bits)

void usb_cdc_set_line_coding(void)
{
    // Make sure that EP0 has RX packet ready
    if (!(*USBC_REG_CSR0 & USBC_BP_CSR0_D_RX_PKT_READY)) {
        // nothing to read, return and wait for the next interrupt
        return;
    }

    // To be safe, only mask the valid part of the count register
    uint32 cnt = *USBC_REG_COUNT0 & 0x7F;
    if (cnt != 7) {
        // unexpected length -> abort and exit
        *USBC_REG_CSR0 = USBC_BP_CSR0_D_SERVICED_RX_PKT_READY | USBC_BP_CSR0_D_SEND_STALL;
        usb_ep0_state = EP0_IDLE;
        return;
    }

    uint8 data[7];

    // Read 7 bytes: 2x 32-bit read from EPFIFO0 (second read has 3 bytes used)
    uint32 v0 = *USBC_REG_EPFIFO0;
    data[0] = (uint8)(v0 & 0xFF);
    data[1] = (uint8)((v0 >> 8) & 0xFF);
    data[2] = (uint8)((v0 >> 16) & 0xFF);
    data[3] = (uint8)((v0 >> 24) & 0xFF);

    uint32 v1 = *USBC_REG_EPFIFO0;
    data[4] = (uint8)(v1 & 0xFF);
    data[5] = (uint8)((v1 >> 8) & 0xFF);
    data[6] = (uint8)((v1 >> 16) & 0xFF);

    // Acknowledge that we've read the OUT packet
    *USBC_REG_CSR0 = USBC_BP_CSR0_D_SERVICED_RX_PKT_READY;

    // Save settings
    port_line_coding.dwDTERate   = (uint32)(data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24));
    port_line_coding.bCharFormat = data[4];
    port_line_coding.bParityType = data[5];
    port_line_coding.bDataBits   = data[6];
    port_line_coding_flag = 1;

    // Signal status stage (ACK) - host expects status stage -> send DATA END
    *USBC_REG_CSR0 = USBC_BP_CSR0_D_DATA_END;

    // Return to IDLE
    usb_ep0_state = EP0_IDLE;
}

//------------------------------------------------------------------------------

// CDC: GET_LINE_CODING (0x21)
// The host queries the current line parameters

void usb_cdc_get_line_coding(void)
{
    ep0_data_length  = sizeof(USB_CDC_LineCoding);
    ep0_data_pointer = (uint8 *)&port_line_coding;
}

//------------------------------------------------------------------------------

// CDC: SET_CONTROL_LINE_STATE (0x22)
// bRequestType = 0x21, wValue = [bit0 = DTR, bit1 = RTS]

void usb_cdc_set_control_line_state(uint16 value) 
{
    uint32 was_open = dtr_state || rts_state;     //v1.01m4

    dtr_state = value & 1;
    rts_state = (value >> 1) & 1;

    // If the host sends DTR=1, we consider it an "open" port
    if (dtr_state || rts_state) usb_connect = 1; else usb_connect = 0;

    //v1.01m4: the port opened now: a clean line for the first command
    if(usb_connect && !was_open)
      usb_CDC_line_reset();
}

//==============================================================================



//v1.01g1: the USB Host code is in usb_host.c now (NetBeans was open in v1.01g0, so it was put here first)
#if 0 //v1.01g1: moved to usb_host.c
//==================================================================================================================================
//v1.01g0: USB HOST (see usb_host.h). MUSB host mode with the sunxi register layout (Linux musb/sunxi.c):
//POWER 0x40, DEVCTL 0x41, INDEX 0x42, INTUSB 0x4C; per endpoint (INDEX) 0x80.. as in device mode; host only:
//TXTYPE 0x8C, TXINTERVAL / NAKLIMIT0 0x8D, RXTYPE 0x8E, RXINTERVAL 0x8F, TXFUNCADDR 0x98, RXFUNCADDR 0x9C.
//The PHY's ID and VBUS are forced in ISCR (no pins on this board): ID low = host (A device), VBUS valid high.
//Everything is polled from the main loop / generator menu, the USB interrupt sources stay off.
//Endpoints of the scope: EP0 control, EP1 bulk OUT to the device, EP2 bulk IN from the device.
//==================================================================================================================================

#define UH_BASE              0x01C13000
#define UH_R8(o)             (*(volatile uint8  *)(UH_BASE + (o)))
#define UH_R16(o)            (*(volatile uint16 *)(UH_BASE + (o)))
#define UH_R32(o)            (*(volatile uint32 *)(UH_BASE + (o)))

#define UH_POWER             0x40
#define UH_DEVCTL            0x41
#define UH_INDEX             0x42
#define UH_VEND0             0x43
#define UH_INTUSB            0x4C
#define UH_TXMAXP            0x80
#define UH_CSR0              0x82
#define UH_TXCSR             0x82
#define UH_RXMAXP            0x84
#define UH_RXCSR             0x86
#define UH_COUNT0            0x88
#define UH_RXCOUNT           0x88
#define UH_TYPE0             0x8C
#define UH_TXTYPE            0x8C
#define UH_NAKLIMIT0         0x8D
#define UH_TXINTERVAL        0x8D
#define UH_RXTYPE            0x8E
#define UH_RXINTERVAL        0x8F
#define UH_TXFIFOSZ          0x90
#define UH_TXFIFOADD         0x92
#define UH_RXFIFOSZ          0x94
#define UH_RXFIFOADD         0x96
#define UH_TXFUNCADDR        0x98
#define UH_TXHUBADDR         0x9A
#define UH_TXHUBPORT         0x9B
#define UH_RXFUNCADDR        0x9C
#define UH_RXHUBADDR         0x9E
#define UH_RXHUBPORT         0x9F
#define UH_FIFO(n)           (0x00 + ((n) * 4))

#define UH_POWER_RESET       0x08
#define UH_POWER_HSMODE      0x10
#define UH_POWER_HSENAB      0x20

#define UH_DEVCTL_SESSION    0x01
#define UH_DEVCTL_LSDEV      0x20
#define UH_DEVCTL_FSDEV      0x40

#define UH_INT_CONNECT       0x10
#define UH_INT_DISCONNECT    0x20
#define UH_INT_VBUSERROR     0x80

#define UH_CSR0_RXPKTRDY     0x0001
#define UH_CSR0_TXPKTRDY     0x0002
#define UH_CSR0_RXSTALL      0x0004
#define UH_CSR0_SETUPPKT     0x0008
#define UH_CSR0_ERROR        0x0010
#define UH_CSR0_REQPKT       0x0020
#define UH_CSR0_STATUSPKT    0x0040
#define UH_CSR0_NAKTIMEOUT   0x0080
#define UH_CSR0_FLUSHFIFO    0x0100

#define UH_TXCSR_TXPKTRDY    0x0001
#define UH_TXCSR_ERROR       0x0004
#define UH_TXCSR_FLUSHFIFO   0x0008
#define UH_TXCSR_RXSTALL     0x0020
#define UH_TXCSR_CLRDATATOG  0x0040
#define UH_TXCSR_NAKTIMEOUT  0x0080
#define UH_TXCSR_MODE        0x2000

#define UH_RXCSR_RXPKTRDY    0x0001
#define UH_RXCSR_ERROR       0x0004
#define UH_RXCSR_DATAERR     0x0008
#define UH_RXCSR_FLUSHFIFO   0x0010
#define UH_RXCSR_REQPKT      0x0020
#define UH_RXCSR_RXSTALL     0x0040
#define UH_RXCSR_CLRDATATOG  0x0080

//ISCR: pull-ups, ID forced low (host), VBUS valid forced high
#define UH_ISCR_HOST         (USBC_BP_ISCR_DPDM_PULLUP_EN | USBC_BP_ISCR_ID_PULLUP_EN | (2 << 14) | (3 << 12))

#define UH_ADDR              1          //address given to the device
#define UH_CTRL_TIMEOUT_MS   500
#define UH_BULK_TIMEOUT_MS   200

static uint32 uh_state     = UH_STATE_OFF;
static uint32 uh_dev       = UH_DEV_NONE;
static uint32 uh_speed     = 2;        //TYPE register speed: 1 high, 2 full, 3 low
static uint32 uh_ep0_maxp  = 8;
static uint32 uh_out_ep    = 0;
static uint32 uh_out_maxp  = 64;
static uint32 uh_in_ep     = 0;
static uint32 uh_in_maxp   = 64;
static uint32 uh_ctrl_if   = 0;        //CDC: the communication interface
static uint32 uh_rx_pending = 0;
static uint32 uh_baud      = 115200;
static char   uh_format[4] = "8N1";
static uint32 uh_tried     = 0;        //1 = set up tried for the device now attached (no retry until it is unplugged)
static uint16 uh_vid       = 0;
static uint16 uh_pid       = 0;
static uint8  uh_buf[256];

//----------------------------------------------------------------------------------------------------------------------------------

uint32 usb_host_active(void)
{
  return(uh_state != UH_STATE_OFF);
}

uint32 usb_host_state(void)
{
  return(uh_state);
}

uint32 usb_host_device(void)
{
  return(uh_dev);
}

void usb_host_forget(void)
{
  //A running session ends (USB disk or device mode started while the host was on)
  if(uh_state != UH_STATE_OFF)
    UH_R8(UH_DEVCTL) = 0;

  uh_state = UH_STATE_OFF;
  uh_dev   = UH_DEV_NONE;
  uh_tried = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------
//Wait until (CSR0 & mask) == want, or an error bit. 0 = ok, -1 error / timeout

static int32 uh_wait_csr0(uint16 mask, uint16 want)
{
  uint32 start = timer0_get_ticks();
  uint16 csr;

  while(1)
  {
    csr = UH_R16(UH_CSR0);

    if(csr & (UH_CSR0_RXSTALL | UH_CSR0_ERROR | UH_CSR0_NAKTIMEOUT))
      return(-1);

    if((csr & mask) == want)
      return(0);

    if((timer0_get_ticks() - start) > UH_CTRL_TIMEOUT_MS)
      return(-1);
  }
}

//Abort a control transfer: clear the requests and errors, empty the FIFO
static void uh_ep0_abort(void)
{
  UH_R8(UH_INDEX) = 0;
  UH_R16(UH_CSR0) = 0;

  if(UH_R16(UH_CSR0) & (UH_CSR0_RXPKTRDY | UH_CSR0_TXPKTRDY))
    UH_R16(UH_CSR0) = UH_CSR0_FLUSHFIFO;

  UH_R16(UH_CSR0) = 0;
}

//Control transfer on EP0. Returns the number of data bytes (IN) / length (OUT), -1 on an error
static int32 uh_control(uint8 reqtype, uint8 request, uint16 value, uint16 index, uint8 *data, uint16 length)
{
  uint8  setup[8];
  uint32 done = 0;
  uint32 n;

  setup[0] = reqtype;
  setup[1] = request;
  setup[2] = value & 0xFF;
  setup[3] = value >> 8;
  setup[4] = index & 0xFF;
  setup[5] = index >> 8;
  setup[6] = length & 0xFF;
  setup[7] = length >> 8;

  UH_R8(UH_INDEX) = 0;

  //Setup stage
  usb_write_to_fifo((void *)(UH_BASE + UH_FIFO(0)), setup, 8);
  UH_R16(UH_CSR0) = UH_CSR0_SETUPPKT | UH_CSR0_TXPKTRDY;

  if(uh_wait_csr0(UH_CSR0_TXPKTRDY, 0) != 0)
  {
    uh_ep0_abort();
    return(-1);
  }

  if(length && (reqtype & 0x80))
  {
    //Data IN stage
    while(done < length)
    {
      UH_R16(UH_CSR0) = UH_CSR0_REQPKT;

      if(uh_wait_csr0(UH_CSR0_RXPKTRDY, UH_CSR0_RXPKTRDY) != 0)
      {
        uh_ep0_abort();
        return(-1);
      }

      n = UH_R16(UH_COUNT0) & 0x7F;

      if(n > (length - done))
        n = length - done;

      usb_read_from_fifo((void *)(UH_BASE + UH_FIFO(0)), &data[done], n);

      //Packet taken
      UH_R16(UH_CSR0) = 0;

      done += n;

      //Short packet: the end
      if(n < uh_ep0_maxp)
        break;
    }

    //Status stage: zero length OUT
    UH_R16(UH_CSR0) = UH_CSR0_STATUSPKT | UH_CSR0_TXPKTRDY;

    if(uh_wait_csr0(UH_CSR0_TXPKTRDY, 0) != 0)
    {
      uh_ep0_abort();
      return(-1);
    }

    UH_R16(UH_CSR0) = 0;
    return(done);
  }

  if(length)
  {
    //Data OUT stage
    while(done < length)
    {
      n = length - done;

      if(n > uh_ep0_maxp)
        n = uh_ep0_maxp;

      usb_write_to_fifo((void *)(UH_BASE + UH_FIFO(0)), &data[done], n);
      UH_R16(UH_CSR0) = UH_CSR0_TXPKTRDY;

      if(uh_wait_csr0(UH_CSR0_TXPKTRDY, 0) != 0)
      {
        uh_ep0_abort();
        return(-1);
      }

      done += n;
    }
  }

  //Status stage: zero length IN
  UH_R16(UH_CSR0) = UH_CSR0_STATUSPKT | UH_CSR0_REQPKT;

  if(uh_wait_csr0(UH_CSR0_RXPKTRDY, UH_CSR0_RXPKTRDY) != 0)
  {
    uh_ep0_abort();
    return(-1);
  }

  UH_R16(UH_CSR0) = 0;

  return(length);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Serial set up

//CH340 line control register from "8N1" style text: 0x80 RX on, 0x40 TX on, 0x03 8 bits, 0x08 parity, 0x10 even, 0x04 2 stop
static uint16 uh_ch340_lcr(void)
{
  uint16 lcr = 0xC0 | 0x03;

  if((uh_format[1] == 'E') || (uh_format[1] == 'e'))
    lcr |= 0x08 | 0x10;
  else if((uh_format[1] == 'O') || (uh_format[1] == 'o'))
    lcr |= 0x08;

  if(uh_format[2] == '2')
    lcr |= 0x04;

  return(lcr);
}

static int32 uh_ch340_setup(void)
{
  uint32 factor, divisor;
  uint16 a;

  //Version, serial init
  if(uh_control(0xC0, 0x5F, 0, 0, uh_buf, 2) < 0)
    return(-1);

  if(uh_control(0x40, 0xA1, 0, 0, 0, 0) < 0)
    return(-1);

  //Baud rate (CH341 clock 12 MHz: factor and divisor, as the older Linux ch341 driver)
  factor  = 1532620800 / (uh_baud ? uh_baud : 9600);
  divisor = 3;

  while((factor > 0xFFF0) && divisor)
  {
    factor >>= 3;
    divisor--;
  }

  if(factor > 0xFFF0)
    factor = 0xFFF0;

  factor = 0x10000 - factor;
  a = (factor & 0xFF00) | divisor;

  if(uh_control(0x40, 0x9A, 0x1312, a, 0, 0) < 0)
    return(-1);

  if(uh_control(0x40, 0x9A, 0x0F2C, factor & 0xFF, 0, 0) < 0)
    return(-1);

  //Data bits, parity, stop bits, receiver and transmitter on
  if(uh_control(0x40, 0x9A, 0x2518, uh_ch340_lcr(), 0, 0) < 0)
    return(-1);

  //DTR and RTS on (the bits are active low)
  if(uh_control(0x40, 0xA4, (uint16)~(0x20 | 0x40), 0, 0, 0) < 0)
    return(-1);

  return(0);
}

static int32 uh_cdc_setup(void)
{
  uint8 lc[7];

  lc[0] = uh_baud & 0xFF;
  lc[1] = (uh_baud >> 8) & 0xFF;
  lc[2] = (uh_baud >> 16) & 0xFF;
  lc[3] = (uh_baud >> 24) & 0xFF;
  lc[4] = (uh_format[2] == '2') ? 2 : 0;
  lc[5] = ((uh_format[1] == 'E') || (uh_format[1] == 'e')) ? 2 : ((uh_format[1] == 'O') || (uh_format[1] == 'o')) ? 1 : 0;
  lc[6] = 8;

  //SET_LINE_CODING, SET_CONTROL_LINE_STATE (DTR, RTS); a device that refuses them may still work
  uh_control(0x21, 0x20, 0, uh_ctrl_if, lc, 7);
  uh_control(0x21, 0x22, 3, uh_ctrl_if, 0, 0);

  return(0);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Bulk endpoints of the scope: EP1 OUT (TX FIFO at 64), EP2 IN (RX FIFO at 576), 512 byte FIFOs, single buffered

static void uh_setup_bulk(void)
{
  uint8 type = (uh_speed << 6) | (2 << 4);

  UH_R8(UH_INDEX) = 1;
  UH_R8(UH_TXFUNCADDR) = UH_ADDR;
  UH_R8(UH_TXHUBADDR)  = 0;
  UH_R8(UH_TXHUBPORT)  = 0;
  UH_R16(UH_TXMAXP)    = uh_out_maxp;
  UH_R8(UH_TXTYPE)     = type | (uh_out_ep & 0x0F);
  UH_R8(UH_TXINTERVAL) = 0;                 //NAK limit off
  UH_R8(UH_TXFIFOSZ)   = 6;                 //512 bytes
  UH_R16(UH_TXFIFOADD) = 64 / 8;
  UH_R16(UH_TXCSR)     = UH_TXCSR_MODE | UH_TXCSR_CLRDATATOG | UH_TXCSR_FLUSHFIFO;
  UH_R16(UH_TXCSR)     = UH_TXCSR_MODE;

  UH_R8(UH_INDEX) = 2;
  UH_R8(UH_RXFUNCADDR) = UH_ADDR;
  UH_R8(UH_RXHUBADDR)  = 0;
  UH_R8(UH_RXHUBPORT)  = 0;
  UH_R16(UH_RXMAXP)    = uh_in_maxp;
  UH_R8(UH_RXTYPE)     = type | (uh_in_ep & 0x0F);
  UH_R8(UH_RXINTERVAL) = 0;
  UH_R8(UH_RXFIFOSZ)   = 6;
  UH_R16(UH_RXFIFOADD) = (64 + 512) / 8;
  UH_R16(UH_RXCSR)     = UH_RXCSR_CLRDATATOG | UH_RXCSR_FLUSHFIFO;
  UH_R16(UH_RXCSR)     = 0;

  UH_R8(UH_INDEX) = 0;

  uh_rx_pending = 0;
}

//----------------------------------------------------------------------------------------------------------------------------------
//Reset, address, descriptors, configuration, serial set up. 0 when ready

static int32 uh_enumerate(void)
{
  int32  n;
  uint32 total, i, cfgvalue;
  uint32 ifclass = 0, ifnum = 0;
  uint32 in_ep = 0, in_maxp = 0, out_ep = 0, out_maxp = 0;
  uint32 data_in = 0, data_in_maxp = 0, data_out = 0, data_out_maxp = 0;
  uint32 cdc_found = 0;

  uh_dev = UH_DEV_NONE;

  //Let the device settle, then bus reset
  timer0_delay(100);
  UH_R8(UH_POWER) |= UH_POWER_RESET;
  timer0_delay(60);
  UH_R8(UH_POWER) &= ~UH_POWER_RESET;
  timer0_delay(20);

  //Speed
  if(UH_R8(UH_POWER) & UH_POWER_HSMODE)
    uh_speed = 1;
  else if(UH_R8(UH_DEVCTL) & UH_DEVCTL_LSDEV)
    uh_speed = 3;
  else
    uh_speed = 2;

  //EP0 to address 0, 8 bytes until the descriptor tells more
  uh_ep0_maxp = 8;
  UH_R8(UH_INDEX)      = 0;
  UH_R8(UH_TXFUNCADDR) = 0;
  UH_R8(UH_TXHUBADDR)  = 0;
  UH_R8(UH_TXHUBPORT)  = 0;
  UH_R8(UH_TYPE0)      = uh_speed << 6;
  UH_R8(UH_NAKLIMIT0)  = 0;

  if(uh_control(0x80, 0x06, 0x0100, 0, uh_buf, 8) < 8)
    return(-1);

  uh_ep0_maxp = uh_buf[7] ? uh_buf[7] : 8;

  //Address
  if(uh_control(0x00, 0x05, UH_ADDR, 0, 0, 0) < 0)
    return(-1);

  timer0_delay(10);
  UH_R8(UH_INDEX)      = 0;
  UH_R8(UH_TXFUNCADDR) = UH_ADDR;

  //Device descriptor
  if(uh_control(0x80, 0x06, 0x0100, 0, uh_buf, 18) < 18)
    return(-1);

  uh_vid = uh_buf[8]  | (uh_buf[9] << 8);
  uh_pid = uh_buf[10] | (uh_buf[11] << 8);

  //Configuration descriptor: first the header, then all
  if(uh_control(0x80, 0x06, 0x0200, 0, uh_buf, 9) < 9)
    return(-1);

  total = uh_buf[2] | (uh_buf[3] << 8);

  if(total > sizeof(uh_buf))
    total = sizeof(uh_buf);

  n = uh_control(0x80, 0x06, 0x0200, 0, uh_buf, total);

  if(n < 9)
    return(-1);

  cfgvalue = uh_buf[5];

  //Interfaces and bulk endpoints (the ones of a CDC data interface preferred)
  for(i = 0; (i + 2) <= (uint32)n; )
  {
    uint32 len  = uh_buf[i];
    uint32 type = uh_buf[i + 1];

    if((len < 2) || ((i + len) > (uint32)n))
      break;

    if((type == 4) && (len >= 9))
    {
      ifnum   = uh_buf[i + 2];
      ifclass = uh_buf[i + 5];

      if(ifclass == 0x02)
      {
        uh_ctrl_if = ifnum;
        cdc_found  = 1;
      }
    }
    else if((type == 5) && (len >= 7) && ((uh_buf[i + 3] & 3) == 2))
    {
      uint32 ep   = uh_buf[i + 2];
      uint32 maxp = uh_buf[i + 4] | (uh_buf[i + 5] << 8);

      if(ep & 0x80)
      {
        if(!in_ep)  { in_ep = ep;  in_maxp = maxp; }
        if(ifclass == 0x0A) { data_in = ep; data_in_maxp = maxp; }
      }
      else
      {
        if(!out_ep) { out_ep = ep; out_maxp = maxp; }
        if(ifclass == 0x0A) { data_out = ep; data_out_maxp = maxp; }
      }
    }

    i += len;
  }

  if(data_in && data_out)
  {
    in_ep = data_in;   in_maxp = data_in_maxp;
    out_ep = data_out; out_maxp = data_out_maxp;
  }

  if(!in_ep || !out_ep)
    return(-1);

  uh_in_ep    = in_ep & 0x0F;
  uh_in_maxp  = in_maxp ? in_maxp : 64;
  uh_out_ep   = out_ep & 0x0F;
  uh_out_maxp = out_maxp ? out_maxp : 64;

  //Configuration
  if(uh_control(0x00, 0x09, cfgvalue, 0, 0, 0) < 0)
    return(-1);

  uh_setup_bulk();

  //Serial set up by the kind of device
  if((uh_vid == 0x1A86) && ((uh_pid == 0x7523) || (uh_pid == 0x5523) || (uh_pid == 0x7522)))
  {
    uh_dev = UH_DEV_CH340;

    if(uh_ch340_setup() != 0)
      return(-1);
  }
  else if(cdc_found)
  {
    uh_dev = UH_DEV_CDC;
    uh_cdc_setup();
  }
  else
  {
    uh_dev = UH_DEV_GENERIC;
  }

  return(0);
}

//----------------------------------------------------------------------------------------------------------------------------------

void usb_host_start(uint32 baud, const char *format)
{
  uint32 i;

  uh_baud = baud ? baud : 115200;

  for(i = 0; (i < 3) && format && format[i]; i++)
    uh_format[i] = format[i];

  uh_format[i ? i : 0] = 0;

  if(!i)
  {
    uh_format[0] = '8';
    uh_format[1] = 'N';
    uh_format[2] = '1';
    uh_format[3] = 0;
  }

  if(uh_state != UH_STATE_OFF)
    return;

  //Device mode off: interrupts off, no pull-up on D+
  usb_device_disable();

  //No USB interrupt sources in host mode (polled)
  *USBC_REG_INTUSBE = 0;
  *USBC_REG_INTTXE  = 0;
  *USBC_REG_INTRXE  = 0;

  //ID low (host), VBUS valid
  *USBC_REG_ISCR = UH_ISCR_HOST;

  //PIO mode, high speed allowed, session on
  UH_R8(UH_VEND0)  = 0;
  UH_R8(UH_POWER)  = UH_POWER_HSENAB;
  UH_R8(UH_DEVCTL) = UH_DEVCTL_SESSION;

  //Old interrupt flags away
  (void)UH_R8(UH_INTUSB);
  *USBC_REG_INTTX = 0xFFFF;
  *USBC_REG_INTRX = 0xFFFF;

  uh_state = UH_STATE_WAIT;
  uh_dev   = UH_DEV_NONE;
  uh_tried = 0;
}

void usb_host_stop(void)
{
  if(uh_state == UH_STATE_OFF)
    return;

  //End the session
  UH_R8(UH_DEVCTL) = 0;
  timer0_delay(20);

  usb_host_forget();

  //Back to the device mode as set (serial link to the PC or nothing, as after the start)
  usb_device_init();

  if(USB_CH340 == 1)
  {
    usb_device_enable();
  }
}

void usb_host_poll(void)
{
  uint8 irq, devctl;

  if(uh_state == UH_STATE_OFF)
    return;

  irq    = UH_R8(UH_INTUSB);
  devctl = UH_R8(UH_DEVCTL);

  //Session dropped (VBUS error): on again
  if((irq & UH_INT_VBUSERROR) || !(devctl & UH_DEVCTL_SESSION))
  {
    UH_R8(UH_DEVCTL) = UH_DEVCTL_SESSION;
  }

  //Device gone
  if(irq & UH_INT_DISCONNECT)
  {
    uh_state = UH_STATE_WAIT;
    uh_dev   = UH_DEV_NONE;
    uh_tried = 0;
  }

  //Device there (connect flag or the line state) and not set up yet
  if((uh_state == UH_STATE_WAIT) && !uh_tried && ((irq & UH_INT_CONNECT) || (devctl & (UH_DEVCTL_LSDEV | UH_DEVCTL_FSDEV))))
  {
    uh_tried = 1;

    if(uh_enumerate() == 0)
      uh_state = UH_STATE_READY;
    else
      uh_state = UH_STATE_ERROR;
  }

  //After an error: unplugged (line state gone) means a new try on the next connect
  if((uh_state == UH_STATE_ERROR) && !(devctl & (UH_DEVCTL_LSDEV | UH_DEVCTL_FSDEV)))
  {
    uh_state = UH_STATE_WAIT;
    uh_tried = 0;
  }
}

uint32 usb_host_write(const uint8 *data, uint32 length)
{
  uint32 n, start;
  uint16 csr;

  if(uh_state != UH_STATE_READY)
    return(0);

  UH_R8(UH_INDEX) = 1;

  while(length)
  {
    n = (length > uh_out_maxp) ? uh_out_maxp : length;

    //Previous packet gone?
    start = timer0_get_ticks();

    while((csr = UH_R16(UH_TXCSR)) & UH_TXCSR_TXPKTRDY)
    {
      if((timer0_get_ticks() - start) > UH_BULK_TIMEOUT_MS)
        break;
    }

    if(csr & (UH_TXCSR_TXPKTRDY | UH_TXCSR_ERROR | UH_TXCSR_RXSTALL | UH_TXCSR_NAKTIMEOUT))
    {
      //Not taken: empty the FIFO, errors off
      UH_R16(UH_TXCSR) = UH_TXCSR_MODE | UH_TXCSR_FLUSHFIFO;
      UH_R16(UH_TXCSR) = UH_TXCSR_MODE;
      UH_R8(UH_INDEX) = 0;
      return(0);
    }

    usb_write_to_fifo((void *)(UH_BASE + UH_FIFO(1)), (void *)data, n);
    UH_R16(UH_TXCSR) = UH_TXCSR_MODE | UH_TXCSR_TXPKTRDY;

    data   += n;
    length -= n;
  }

  //Wait for the last packet
  start = timer0_get_ticks();

  while((csr = UH_R16(UH_TXCSR)) & UH_TXCSR_TXPKTRDY)
  {
    if((timer0_get_ticks() - start) > UH_BULK_TIMEOUT_MS)
      break;
  }

  UH_R8(UH_INDEX) = 0;

  if(csr & (UH_TXCSR_TXPKTRDY | UH_TXCSR_ERROR | UH_TXCSR_RXSTALL | UH_TXCSR_NAKTIMEOUT))
  {
    UH_R8(UH_INDEX) = 1;
    UH_R16(UH_TXCSR) = UH_TXCSR_MODE | UH_TXCSR_FLUSHFIFO;
    UH_R16(UH_TXCSR) = UH_TXCSR_MODE;
    UH_R8(UH_INDEX) = 0;
    return(0);
  }

  return(1);
}

int32 usb_host_read(uint8 *buffer, uint32 size)
{
  uint16 csr;
  uint32 n = 0;

  if(uh_state != UH_STATE_READY)
    return(0);

  UH_R8(UH_INDEX) = 2;

  csr = UH_R16(UH_RXCSR);

  if(csr & (UH_RXCSR_ERROR | UH_RXCSR_RXSTALL))
  {
    //Errors off, a new request below
    UH_R16(UH_RXCSR) = 0;
    uh_rx_pending = 0;
  }
  else if(csr & UH_RXCSR_RXPKTRDY)
  {
    n = UH_R16(UH_RXCOUNT);

    if(n > size)
      n = size;

    usb_read_from_fifo((void *)(UH_BASE + UH_FIFO(2)), buffer, n);

    //Packet taken (the rest of a too long packet is dropped)
    UH_R16(UH_RXCSR) = 0;
    uh_rx_pending = 0;
  }

  //Ask for the next packet; the controller repeats it until the device has data
  if(!uh_rx_pending)
  {
    UH_R16(UH_RXCSR) = UH_RXCSR_REQPKT;
    uh_rx_pending = 1;
  }

  UH_R8(UH_INDEX) = 0;

  return(n);
}
#endif
