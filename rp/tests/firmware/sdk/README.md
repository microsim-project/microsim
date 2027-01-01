# Firmware with the Pico SDK

`divide.c` divides at run time and prints the results on a Raspberry Pi Pico's
UART0. `measure.c` prints what the ADC and the DMA measure there, `shout.c` is a
serial port over USB, `launch.c` runs code on core 1, `keys.c` prints what is typed
on a USB keyboard, the watchdog resets `reboot.c`, `frequencies.c` prints what the
frequency counter measures, `revive.c` stops its own PLL, `sleep.c` sleeps until
the timer and the RTC wake it, and `dormant.c` stops all clocks until a pin does.
They are built with Raspberry Pi's
[Pico SDK](https://github.com/raspberrypi/pico-sdk) 2.3.1, the submodule
`vendor/pico-sdk`. `../build.sh` builds them.

The Pico SDK is by Raspberry Pi (Trading) Ltd., under the BSD 3-Clause License
in its `LICENSE.TXT`, and the programs have parts of it.
