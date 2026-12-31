// TinyUSB as a device with one serial port, on the USB that USB_PORT says.
#pragma once

#define CFG_TUSB_MCU OPT_MCU_LPC55
#define CFG_TUSB_OS OPT_OS_NONE
#if USB_PORT == 1
#define CFG_TUSB_RHPORT1_MODE (OPT_MODE_DEVICE | OPT_MODE_HIGH_SPEED)
// The endpoint list and the buffers have to be in the USB RAM.
#define CFG_TUD_MEM_SECTION __attribute__((section("m_usb_global")))
#else
#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#endif
#define CFG_TUD_ENDPOINT0_SIZE 64
#define CFG_TUD_CDC 1
#define CFG_TUD_CDC_RX_BUFSIZE CFG_TUD_CDC_EP_BUFSIZE
#define CFG_TUD_CDC_TX_BUFSIZE CFG_TUD_CDC_EP_BUFSIZE
#define CFG_TUD_CDC_EP_BUFSIZE (TUD_OPT_HIGH_SPEED ? 512 : 64)
// The controller's buffers start at a multiple of 64 bytes.
#define CFG_TUD_MEM_ALIGN __attribute__((aligned(64)))
