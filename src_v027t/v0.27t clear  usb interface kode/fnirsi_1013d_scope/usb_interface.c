//----------------------------------------------------------------------------------------------------------------------------------

#include "ccu_control.h"
#include "usb_interface.h"
#include "interrupt.h"
#include "timer.h"
#include "display_lib.h"

#include "mass_storage_class.h"
#include "cdc_class.h"
#include "PC_interface.h"
#include "sd_card_interface.h"
#include "menu.h"
#include "fpga_control.h"
#include "scope_functions.h"
#include "statemachine.h"
#include "touchpanel.h"
#include "scpi.h"

#include <string.h>

//----------------------------------------------------------------------------------------------------------------------------------

void usb_device_irq_handler(void);
void usb_device_CDC_irq_handler(void);//*

int32 usb_device_write_data_ep_pack(int32 ep, uint8 * databuf, int32 len);

//----------------------------------------------------------------------------------------------------------------------------------

uint8  current_speed = USB_SPEED_UNKNOWN;
uint32 usb_connect = 0;
int32  usb_ep0_state = EP0_IDLE;

//Bytes received on the CDC data endpoint. The interrupt handler puts them in (cdc_rx_head),
//usb_CDC_receive_callback takes them out (cdc_rx_tail). A ring is needed because the PC can
//send several command lines, each in its own packet, while one command is still being handled.
#define CDC_RX_RING_SIZE   2048     //Power of two
#define CDC_RX_PACKET_MAX   512     //Largest packet of the endpoint

static uint8           cdc_rx_ring[CDC_RX_RING_SIZE];
static volatile uint32 cdc_rx_head = 0;
static volatile uint32 cdc_rx_tail = 0;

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
void usb_device_init(void)
{
    // Force a real PHY reset pulse: when this code is loaded fresh via FEL, the BootROM's
    // own FEL USB session has already left CCU_USBPHY_CFG_RST set (PHY out of reset), so
    // just OR'ing the bit in again below is a no-op and the host never sees a disconnect.
    // Explicitly assert reset first, then release it, so the host always notices a fresh
    // enumeration regardless of whether we're a cold boot or a FEL warm boot.
    *CCU_USBPHY_CFG &= ~CCU_USBPHY_CFG_RST;
    timer0_delay(10);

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
        timer0_delay(200);

        // Attach correct interrupt handler for CH340
        setup_interrupt(USB_IRQ_NUM, usb_device_CDC_irq_handler, 2);

        // Enable USB device
        usb_device_enable();

        // Wait for host detection and stabilize enumeration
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

void usb_device_enable(void)
{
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
  if(USB_CH340==1) *USBC_REG_INTUSBE |= USBC_BP_INTUSB_SOF;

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
                          ep0_data_length  = sizeof(Mass_Storage_ConfDesc);
                          ep0_data_pointer = (uint8 *)&Mass_Storage_ConfDesc;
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
                      *USBC_REG_RXMAXP = 512;
    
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
                      *USBC_REG_TXMAXP = 512;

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

              //Check if done with data. This is only the case when not switched to another state
              if(usb_ep0_state == EP0_IDLE)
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

void usb_device_CDC_irq_handler(void)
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

        *USBC_REG_CSR0  = USBC_BP_CSR0_D_FLUSH_FIFO; // FIX: po resete vyčisti FIFO

        *USBC_REG_TXCSR = 0;
        *USBC_REG_RXCSR = 0;
        
        *USBC_REG_TXCSR |= USBC_BP_TXCSR_D_FLUSH_FIFO;
        *USBC_REG_RXCSR |= USBC_BP_RXCSR_D_FLUSH_FIFO;

    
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
                          ep0_data_length  = sizeof(CDC_ConfDesc);
                          ep0_data_pointer = (uint8 *)&CDC_ConfDesc;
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
                      *USBC_REG_RXMAXP = CDC_BULK_MAX_PACKET;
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
                      *USBC_REG_TXMAXP = CDC_BULK_MAX_PACKET;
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

              //Check if done with data. This is only the case when not switched to another state
              if(usb_ep0_state == EP0_IDLE)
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
      static uint8 packet[CDC_RX_PACKET_MAX];
      uint32 length = *USBC_REG_RXCOUNT;
      uint32 index;

      if(length > CDC_RX_PACKET_MAX)
      {
        length = CDC_RX_PACKET_MAX;
      }

      //Read the packet from the FIFO and add it to the ring. Bytes that do not fit are dropped.
      usb_read_from_fifo((void *)USBC_REG_EPFIFO2, packet, length);

      for(index=0;index<length;index++)
      {
        uint32 next = (cdc_rx_head + 1) & (CDC_RX_RING_SIZE - 1);

        if(next == cdc_rx_tail)
        {
          break;
        }

        cdc_rx_ring[cdc_rx_head] = packet[index];
        cdc_rx_head = next;
      }
      //usb_CDC_out_ep_callback(buffer, len);
      //usb_CDC_receive_callback(buffer, len); 
      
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


static uint16 lcd_y = 70;
static uint16 lcd_y2 = 70;
char line[128];

// extern alebo definícia štruktúry (ak nie je v .h)
#define RX_BUFFER_SIZE 320      //Room for a "#FWBUF" line with 128 data bytes as hex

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
static char rx_buffer[RX_BUFFER_SIZE];
static uint32 rx_index = 0;

extern sysparam SysParam;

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

//void usb_CDC_receive_callback(uint8 *data, uint32 len)
void usb_CDC_receive_callback(void)
{
  
       // uint32 len = *USBC_REG_RXCOUNT; // počet prijatých bajtov
      //uint8 data[64]; //max is 512

      // Prečítaj dáta z FIFO
      //usb_read_from_fifo((void *)USBC_REG_EPFIFO2, data, len);
      //usb_CDC_out_ep_callback(buffer, len);
      //usb_CDC_receive_callback(buffer, len); 
      
    //Nothing received: leave at once. This function is also called from every touch panel
    //poll, so it must be cheap and must not change any display state when idle.
    //Also leave when a command is already being handled further up the call stack (a command
    //handler can end up in the touch panel poll): its parameters still point into rx_buffer.
    static uint8 handling = 0;

    if (handling || (cdc_rx_head == cdc_rx_tail))
        return;

    handling = 1;

    *USBC_REG_INTTXE &= ~USBC_INTTX_FLAG_EP2;
    *USBC_REG_INTTX = USBC_INTTX_FLAG_EP2;
    

    //Handle everything received so far, one byte at a time, also what arrives meanwhile
    while (cdc_rx_tail != cdc_rx_head)
    {
        char c = (char)cdc_rx_ring[cdc_rx_tail];

        cdc_rx_tail = (cdc_rx_tail + 1) & (CDC_RX_RING_SIZE - 1);

        if (c == '\n' || c == '\r')
        {
            rx_buffer[rx_index] = 0;
            rx_index = 0;

            //A complete command line from the PC proves this build can be reached over USB
            dev_session_confirm();

            //An empty line (the second half of a CR LF line end) is not a command
            if (rx_buffer[0] == 0)
                continue;

            //Everything that is not one of the '#' commands below is SCPI
            if (rx_buffer[0] != '#')
            {
                scpi_execute(rx_buffer);
                continue;
            }

            //if (!first_command_received)
            //{
              //  first_command_received = 1;
                //usb_CDC_send_text("#OK,CONNECTED\n");//usb_CDC_send_text1
                //usb_CDC_in_ep_callback();
            //}

            //display_text(200, lcd_y, (int8*)rx_buffer);
            //lcd_y += 10;
            //if (lcd_y > 450) lcd_y = 70;
            
/*
         if (usb_tx_busy) {
        usb_CDC_send_text("#BUSY\n");
        usb_CDC_in_ep_callback();
        return;
 }
 */
        
    

            //------------------------------------------------------------------
            //  #WAV2,3 — odpoveď pre SignalSource:DataBuffer2
            //------------------------------------------------------------------
            if ((strncmp(rx_buffer, "#WAV2,3", 7) == 0)&&(!usb_tx_busy))  //  #WAV2,3
            {
              


    usb_tx_busy = 1;   // označ, že začíname veľký prenos
    usb_CDC_send_text("#OK,");

    // --- SysParam (presne 320 bajtov) ---
    uint8 *sp = (uint8 *)&SysParam;
    for (int i = 0; i < 320; i++)
        send_hex_byte(sp[i]);

    //usb_CDC_send_data((uint8*)",", 1);
    usb_CDC_send_text(",");

    // --- CH1 dáta (4801 vzoriek) ---
/*
     static uint8 ch1_data[4801];
    for (int j = 0; j < 4801; j++)
        ch1_data[j] = (uint8)((j % 254) + 1);

    for (int j = 0; j < 4801; j++)
        send_hex_byte(ch1_data[j]);
 */
    
    // --- CH1 dáta (4801 vzoriek) ---
static uint8 ch1_data[4801];
uint8 ch1_data1;

// 1️⃣ Skutočné vzorky z osciloskopu (napr. 3000 bodov)
for (int j = 0; j < 3000; j++)
{
    // preber údaje zo vstupného bufferu osciloskopu
    ch1_data1 = (uint8)(scopesettings.channel1.tracebuffer[j] & 0xFF);
    //Get the sample and adjust the data for the correct voltage per div setting
    //ch1_data[j]  = (ch1_data[j]  * scopesettings.channel1.input_calibration[scopesettings.channel1.samplevoltperdiv]) >> VOLTAGE_SHIFTER;
    ch1_data[j]  = (ch1_data1  * scopesettings.channel1.input_calibration[scopesettings.channel1.samplevoltperdiv]) >> VOLTAGE_SHIFTER;
}

// 2️⃣ Zvyšok doplň hodnotou 128 (až do 4801 bajtov)
for (int j = 3000; j < 4801; j++)
{
    ch1_data[j] = 128;
}

// 3️⃣ Odoslanie dát ako HEX
for (int j = 0; j < 4801; j++)
{
    send_hex_byte(ch1_data[j]);
}

    // --- CH2, iba ak zapnutý ---
  //  if (((uint8 *)&SysParam)[2] == 1)
   // {
        usb_CDC_send_text(",");//usb_CDC_send_data((uint8*)",", 1);
        static uint8 ch2_data[4801];
// 1️⃣ Skutočné vzorky z osciloskopu (napr. 3000 bodov)
for (int j = 0; j < 3000; j++)
{
    // preber údaje zo vstupného bufferu osciloskopu
    ch2_data[j] = (uint8)(scopesettings.channel2.tracebuffer[j] & 0xFF);
}

// 2️⃣ Zvyšok doplň hodnotou 128 (až do 4801 bajtov)
for (int j = 3000; j < 4801; j++)
{
    ch2_data[j] = 128;
}

// 3️⃣ Odoslanie dát ako HEX
for (int j = 0; j < 4801; j++)
{
    send_hex_byte(ch2_data[j]);
}
   // }

    //usb_CDC_send_data((uint8*)"\n", 1);
    usb_CDC_send_text("\n");
    usb_CDC_in_ep_callback();
    
    usb_tx_busy = 0;   // až keď sa všetko dokončí
}


// Implementácia #WAV2,2 v receive callback
else if (strncmp(rx_buffer, "#WAV2,2", 7) == 0)
{
    // Pošli hlavičku
    usb_CDC_send_text("#OK,");

    // --- 1) SysParam: presne 320 bajtov ako HEX ---
    uint8 *sp = (uint8 *)&SysParam;
    const int SYSPARAM_LEN = 320;
    for (int i = 0; i < SYSPARAM_LEN; ++i) {
        send_hex_byte(sp[i]);   // dvoj-hex znaky bez čiarky
    }

    // oddeliť bloky
    usb_CDC_send_text(",");

     // --- CH1 dáta (4801 vzoriek) ---
    static uint8 ch1_data[4801];
    for (int j = 0; j < 4801; j++)
        ch1_data[j] = (uint8)((j % 254) + 1);

    for (int j = 0; j < 4801; j++)
        send_hex_byte(ch1_data[j]);

    // --- CH2, iba ak zapnutý ---
   // if (((uint8 *)&SysParam)[2] == 1)
   // {
        usb_CDC_send_text(",");//usb_CDC_send_data((uint8*)",", 1);
        static uint8 ch2_data[4801];
        for (int k = 0; k < 4801; k++)
            ch2_data[k] = (uint8)(((k + 128) % 254) + 1);
        for (int k = 0; k < 4801; k++)
            send_hex_byte(ch2_data[k]);
  //  }

    // --- koniec správy (newline) ---
    usb_CDC_send_text("\n");

    // Nakopni IN endpoint na odoslanie (po naplnení TX bufferu)
    usb_CDC_in_ep_callback();
}


            //------------------------------------------------------------------
            //  Bežné príkazy
            //------------------------------------------------------------------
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
            else if (my_strcasecmp(rx_buffer, "#READ") == 0)
            {
                usb_CDC_send_text("#OK,");
                uint8 *ptr = (uint8*)&SysParam;
                for (int k = 0; k < sizeof(SysParam); k++)
                {
                    send_hex_byte(ptr[k]);
                    if (k < sizeof(SysParam) - 1)
                        usb_CDC_send_data((uint8*)",", 1);
                }
                usb_CDC_send_data((uint8*)"\n", 1);
                usb_CDC_in_ep_callback();
            }
            else
            {
                usb_CDC_send_text("#ERR,UNKNOWN\n");
                usb_CDC_in_ep_callback();
            }
        }
        else if (rx_index < RX_BUFFER_SIZE - 1)
        {
            rx_buffer[rx_index++] = c;
        }
    }
    *USBC_REG_INTTXE |= USBC_INTTX_FLAG_EP2;

    handling = 0;

    //usb_CDC_in_ep_callback();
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
    if (len > free_space)
        len = free_space; // orez, ak by sa nezmestil celý text

 
    for (uint32 i = 0; i < len; i++)
    {
        usb_tx[usb_tx_in_idx++] = (uint8)text[i];
        usb_tx_in_idx %= sizeof(usb_tx);
    }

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
        while (circular_buffer_free(usb_tx_in_idx, usb_tx_out_idx, sizeof(usb_tx)) == 0)
        {
            //usb_CDC_in_ep_callback();
        }

        usb_tx[usb_tx_in_idx++] = data[i];
        usb_tx_in_idx %= sizeof(usb_tx);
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
    dtr_state = value & 1;
    rts_state = (value >> 1) & 1;

    // If the host sends DTR=1, we consider it an "open" port
    if (dtr_state || rts_state) usb_connect = 1; else usb_connect = 0;
}

//==============================================================================


