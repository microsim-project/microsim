# The host of a USB keyboard

`keys.c` prints what is typed on a USB keyboard, on the OTG_FS of the STM32U575.
It is built with [TinyUSB](https://github.com/hathach/tinyusb) 0.18.0, as the
serial port in `../serial` is, whose `stm32u5xx.h` it shares. `../build.sh`
builds it. TinyUSB has no driver for the STM32U545's USB as a host.

TinyUSB is by Ha Thach and others, under the MIT License in its `LICENSE`, and
the program has parts of it.
