// TinyUSB as a device with one serial port, on USB0.
#pragma once

#define CFG_TUSB_MCU OPT_MCU_LPC55
#define CFG_TUSB_OS OPT_OS_NONE
#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUD_ENDPOINT0_SIZE 64
#define CFG_TUD_CDC 1
#define CFG_TUD_CDC_RX_BUFSIZE 64
#define CFG_TUD_CDC_TX_BUFSIZE 64
#define CFG_TUD_CDC_EP_BUFSIZE 64
// The controller's buffers start at a multiple of 64 bytes.
#define CFG_TUD_MEM_ALIGN __attribute__((aligned(64)))
