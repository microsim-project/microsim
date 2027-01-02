# Firmware for the RP2350 with the Pico SDK

`pico2.c` toggles the LED of a Raspberry Pi Pico 2. `serial.c` prints and echoes
on UART0. `sensors.c` measures with the ADC, reads from an I2C and writes to an
SPI. `cores.c` runs both cores. `blocks.c` uses the PIO blocks, with the
programs of `blocks.pio`, and the DMA. `double.c` computes with doubles and
prints the results. `naps.c` sleeps, goes dormant and has the cores powered
down. `shout.c` and `keys.c` of [`../sdk`](../sdk/README.md) are a serial port
over USB and the host of a keyboard. They are built with Raspberry Pi's [Pico
SDK](https://github.com/raspberrypi/pico-sdk) 2.3.1, the submodule
`vendor/pico-sdk`, for the Hazard3, as `../pico2-riscv.elf`,
`../pico2-serial.elf`, `../pico2-sensors.elf`, `../pico2-cores.elf`,
`../pico2-blocks.elf`, `../pico2-shout.elf`, `../pico2-keys.elf` and
`../pico2-naps.elf`, and for the Cortex-M33, as `../pico2-arm.elf`,
`../pico2-serial-arm.elf`, `../pico2-sensors-arm.elf`, `../pico2-cores-arm.elf`,
`../pico2-blocks-arm.elf`, `../pico2-shout-arm.elf`, `../pico2-keys-arm.elf`,
`../pico2-naps-arm.elf` and `../pico2-double-arm.elf`. `../build.sh` builds
them.

The Pico SDK is by Raspberry Pi (Trading) Ltd., under the BSD 3-Clause License
in its `LICENSE.TXT`, and the programs have parts of it.
