# A serial port over USB

`serial.c` echoes what the host sends in upper case, on the USB of the
STM32U545, on the OTG_FS of the STM32U575 with `STM32U575xx` defined, and on the
OTG_HS of the STM32U5A5 with `STM32U5A5xx`. It is built with
[TinyUSB](https://github.com/hathach/tinyusb) 0.18.0, the submodule of the Pico
SDK in `vendor/pico-sdk`, and for the STM32U5A5 with a later commit.
`../build.sh` builds it, and `../../u5a5/build.sh` that of the STM32U5A5, a second
time with `HIGH_SPEED`, as `serial-high.elf`. Its bulk packets have 512 bytes
then, if the host is capable of high speed.
`stm32u5xx.h` has what TinyUSB takes from ST's header of that name, by hand from
RM0456 rev 7.

TinyUSB is by Ha Thach and others, under the MIT License in its `LICENSE`, and
the program has parts of it.
