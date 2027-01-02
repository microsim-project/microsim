// TinyUSB as the host of one serial port, at the highest speed of the chip.
#pragma once

#define CFG_TUSB_MCU OPT_MCU_STM32U5
#define CFG_TUSB_OS OPT_OS_NONE
#define CFG_TUSB_RHPORT0_MODE OPT_MODE_HOST
#define CFG_TUH_DEVICE_MAX 1
#define CFG_TUH_ENUMERATION_BUFSIZE 256
#define CFG_TUH_CDC 1
#define CFG_TUH_CDC_RX_BUFSIZE 512
#define CFG_TUH_CDC_TX_BUFSIZE 512
#define CFG_TUH_CDC_LINE_CONTROL_ON_ENUM                                                           \
    (CDC_CONTROL_LINE_STATE_DTR | CDC_CONTROL_LINE_STATE_RTS)
#define CFG_TUH_CDC_LINE_CODING_ON_ENUM                                                            \
    {115200, CDC_LINE_CODING_STOP_BITS_1, CDC_LINE_CODING_PARITY_NONE, 8}
