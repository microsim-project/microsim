// TinyUSB as a device with one serial port.
#pragma once

#define CFG_TUSB_MCU OPT_MCU_STM32U5
#define CFG_TUSB_OS OPT_OS_NONE
#ifdef HIGH_SPEED
// Without a speed it is the highest of the chip.
#define CFG_TUSB_RHPORT0_MODE OPT_MODE_DEVICE
#define PACKET 512
#else
#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define PACKET 64
#endif
#define CFG_TUD_ENDPOINT0_SIZE 64
#define CFG_TUD_CDC 1
#define CFG_TUD_CDC_RX_BUFSIZE PACKET
#define CFG_TUD_CDC_TX_BUFSIZE PACKET
#define CFG_TUD_CDC_EP_BUFSIZE PACKET
