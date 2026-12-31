# Firmware with the Pico SDK

`divide.c` divides at run time and prints the results on a Raspberry Pi Pico's
UART0. `measure.c` prints what the ADC and the DMA measure there, `shout.c` is a
serial port over USB, `launch.c` runs code on core 1, and `keys.c` prints what is
typed on a USB keyboard. They are built with Raspberry Pi's
[Pico SDK](https://github.com/raspberrypi/pico-sdk) 2.3.1, the submodule
`vendor/pico-sdk`. `../build.sh` builds them.

The Pico SDK is by Raspberry Pi (Trading) Ltd., under the BSD 3-Clause License
in its `LICENSE.TXT`, and the programs have parts of it.
