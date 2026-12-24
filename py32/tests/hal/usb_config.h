// CherryUSB's configuration: its defaults without a log.
#pragma once

#define CONFIG_USB_PRINTF(...)
#define CONFIG_USB_DBG_LEVEL USB_DBG_ERROR
#define CONFIG_USB_ALIGN_SIZE 4
#define USB_NOCACHE_RAM_SECTION
#define CONFIG_USBDEV_REQUEST_BUFFER_LEN 256
