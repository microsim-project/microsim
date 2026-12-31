# Firmware for the RP2350 with the Pico SDK

`pico2.c` toggles the LED of a Raspberry Pi Pico 2. `serial.c` prints and echoes
on UART0. `sensors.c` measures with the ADC, reads from an I2C and writes to an
SPI. They are built with Raspberry Pi's [Pico
SDK](https://github.com/raspberrypi/pico-sdk) 2.3.1, the submodule
`vendor/pico-sdk`, for the Hazard3, as `../pico2-riscv.elf`,
`../pico2-serial.elf` and `../pico2-sensors.elf`. The first is also built for
the Cortex-M33, as `../pico2-arm.elf`. `../build.sh` builds them.

The Pico SDK is by Raspberry Pi (Trading) Ltd., under the BSD 3-Clause License
in its `LICENSE.TXT`, and the programs have parts of it.
