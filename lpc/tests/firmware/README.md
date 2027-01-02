# Firmware with NXP's MCUXpresso SDK

`blink.c` blinks a pin of an LPC55S69 and lights others by two buttons.
`hello.c` greets over a USART and answers what comes in. `flash.c` writes to a
flash chip on the high-speed SPI and reports over a USART what it reads back.
`eeprom.c` does the same with an EEPROM on I2C. `timers.c` has a PWM signal, and
measures a pulse and answers with a longer one. `pwm.c` does both with the
SCTimer, whose signal is high for as long as the pulse was. `meter.c` measures two voltages
with the ADC, a timer and a DMA. `logic.c` has logic in the PLU, the interrupts
of it and of the comparator, and a sum of the CRC engine. `digest.c` hashes and
encrypts with the engine for that, with a key of the random number generator.
`vault.c` enrolls the PUF, wraps keys with it and encrypts with a hidden one.
`secret.c` has PRINCE encrypt a part of the flash, with a key of the PUF.
`update.c` counts its starts in the flash, with the functions of the boot ROM.
`watch.c` runs the low-power timers and feeds the watchdog until an alarm of the
RTC. `sleep.c` is in deep-sleep mode until an alarm or a button, and `doze.c` in
deep power-down mode. `pair` runs on both CPUs, which talk through the mailbox:
`pair.c` on CPU0, and `cpu1.c` on CPU1, with NXP's start-up code and linker
script for it.
`serial` has a serial port over USB, with TinyUSB, and a README of its own. It
is built for USB0 and, as `serial1.elf`, for USB1.

They are built with the start-up code, the linker script and the drivers of
NXP's [MCUXpresso SDK](https://github.com/nxp-mcuxpresso/mcuxsdk-core) and [its
files for the LPC5500](https://github.com/nxp-mcuxpresso/mcux-devices-lpc), the
submodules `vendor/mcuxsdk-core` and `vendor/mcux-devices-lpc`. `build.sh`
builds them.

The SDK is by Freescale Semiconductor, Inc. and NXP, under the BSD 3-Clause
License in its `COPYING-BSD-3`, and the programs have parts of it.
