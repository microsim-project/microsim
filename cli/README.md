# microsim-cli

The `microsim` command, which runs unmodified firmware on a simulated
microcontroller.

```sh
cargo install microsim-cli
microsim run --chip ATmega328P-PU firmware.elf --uart 38400
```

This runs the firmware for up to a second of simulated time and prints what it
sends over its serial port. `--vcd` writes the waveforms of the pins to a file,
for a viewer such as GTKWave or Surfer. `--swio` prints what firmware built with
ch32fun prints through a CH32V003's debug interface. `microsim run --help` lists
the rest.
The command has the AVR and STM32 chips, the CH32V003, the nRF52840 and the
LPC55S69.

To write tests against simulated hardware, use the
[`microsim`](https://crates.io/crates/microsim) library.
