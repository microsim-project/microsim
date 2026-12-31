# A serial port over USB

`serial.c` echoes what the host sends in upper case, on USB0 of the LPC55S69 or,
as `../serial1.elf`, on USB1. It is built with
[TinyUSB](https://github.com/hathach/tinyusb) 0.18.0, the submodule of the Pico
SDK in `vendor/pico-sdk`, and with NXP's MCUXpresso SDK. `../build.sh` builds
it.

TinyUSB is by Ha Thach and others, under the MIT License in its `LICENSE`, and
the program has parts of it.
