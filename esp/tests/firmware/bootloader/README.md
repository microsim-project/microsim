# ESP-IDF's second stage boot loader

The second stage boot loader of ESP-IDF for the ESP32-C3, which the boot ROM
loads from the start of the flash, for the tests of `microsim-esp`. The published
crate does not have it. It is `esp32c3-bootloader.bin` of the resources of
[espflash](https://github.com/esp-rs/espflash), which builds it from ESP-IDF's
branch `release/v6.1`. It names itself v6.1-829-g9a97f6c54ec.

ESP-IDF is by Espressif, under the Apache License 2.0 in `LICENSE.txt`.
