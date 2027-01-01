# A serial port over USB

`serial.c` echoes what the host sends in upper case, on the USB of the
STM32U545, and on the OTG_FS of the STM32U575 with `STM32U575xx` defined. It is built with [TinyUSB](https://github.com/hathach/tinyusb)
0.18.0, the submodule of the Pico SDK in `vendor/pico-sdk`. `../build.sh` builds
it. `stm32u5xx.h` has what TinyUSB takes from ST's header of that name, by hand
from RM0456 rev 7.

TinyUSB is by Ha Thach and others, under the MIT License in its `LICENSE`, and
the program has parts of it.
