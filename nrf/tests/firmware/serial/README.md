# A serial port over USB

`serial.c` echoes what the host sends in upper case, on the USBD of the
nRF52840, and can wake a suspended host. It is built with
[TinyUSB](https://github.com/hathach/tinyusb) 0.18.0, the submodule of the Pico
SDK in `vendor/pico-sdk`. `../build.sh` builds it.

TinyUSB is by Ha Thach and others, under the MIT License in its `LICENSE`, and
the program has parts of it.
