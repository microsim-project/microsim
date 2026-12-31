// TinyUSB as the host of one keyboard.
#pragma once

#define CFG_TUSB_RHPORT0_MODE OPT_MODE_HOST
#define CFG_TUH_ENABLED 1
#define CFG_TUH_DEVICE_MAX 1
#define CFG_TUH_ENUMERATION_BUFSIZE 256
#define CFG_TUH_HID 1
