# Command line

The `microsim` command runs firmware on a part with nothing else on the board,
without writing any code. It has the AVR and STM32 chips, the CH32V003, the
nRF52840 and the LPC55S69.

```sh
cargo install microsim-cli
```

## Running firmware

`--chip` takes the ordering code, which fixes the package. `--uart` prints what
the firmware sends at that baud rate on the chip's first USART:

```console
$ microsim run --chip ATmega328P-PU hello.elf --uart 38400 --seed 1
Hello from the ATmega328P!
halted after 71.1 ms (1137047 cycles, seed 1): nothing more can happen
```

The firmware is an ELF file, or Intel HEX if its name ends in `.hex`. The run
ends after a second of simulated time, or what `--for` gives, such as `500ms`.
It ends early if nothing more can happen, or with a
[fault or a finding](findings.md):

```console
$ microsim run --chip STM32C031C6T for-another-chip.elf --seed 1
error: U1 (STM32C031C6T): data access outside memory at 0x20008ff8, after 412.8 µs (4840 cycles, seed 1)
```

If the serial port is not on the first USART, or that has a choice of pins,
`--uart-pins` names them, where the part receives first: `--uart-pins PA3,PA2`.

Firmware for the CH32V003 that is built with [ch32fun][ch32fun] prints through
the chip's debug module by default. `--swio` attaches a debug probe to the SWIO
pin and prints that:

```sh
microsim run --chip CH32V003F4P6 firmware.elf --swio
```

An AVR has the 16 MHz crystal, the 5 V supply and the clock fuses of an Arduino
Uno. The other chips run at 3.3 V, and the nRF52840 has its two crystals.

## Waveforms

`--vcd` writes the levels of the pins to a [VCD][vcd] file, for a viewer such as
[GTKWave][gtkwave] or [Surfer][surfer]. `--trace` keeps it to some of the pins:

```sh
microsim run --chip STM32C031C6T blink.elf --vcd blink.vcd --trace PA5
```

## Seeds

Every value that the datasheet leaves open, such as how long a chip takes to
start, follows from the run's [seed](tests.md#seeds). Each run has a new one,
which it prints at the end. Give it back with `--seed` to repeat the run.

`microsim run --help` lists every option.

[ch32fun]: https://github.com/cnlohr/ch32fun
[vcd]: https://en.wikipedia.org/wiki/Value_change_dump
[gtkwave]: https://gtkwave.github.io/gtkwave/
[surfer]: https://surfer-project.org/
