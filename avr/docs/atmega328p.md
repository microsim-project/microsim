# ATmega328P

Microchip's 8-bit megaAVR, the chip of the Arduino Uno. It runs from its flash,
an ELF or a HEX file, and all of its peripherals have a model. The fuses choose
its clock: the RC oscillator, the 128 kHz oscillator, a crystal on XTAL1 and
XTAL2, or a clock on XTAL1.

```rust,ignore
let u1 = microsim::part("ATmega328P-PU")?
    .rails(rails)
    .fuse("CKSEL", 0b1111)?
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has the whole example, with the crystal.

What the datasheet leaves open is as an ATmega2560 on a board was measured to do,
or else as Microchip's simulator has it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most of
what the datasheet rules out or leaves open.

- **TWI**: losing the arbitration to another master, a START or a STOP within a
  byte, the general call address with the read bit, and being addressed while a
  START of its own waits for the bus.
- **Timer/Counter1**: the noise canceler of the input capture.
- **Timer/Counter2**: a reset of its prescaler with PSRASY, and TSM, while it
  counts TOSC1, and a clock on TOSC1 that changes.
- **Self-programming**: a reset while a page is erased or written, and writing
  the lock bits with the interrupt EE READY enabled.
- **SPI**: SS pulled low during a byte that it sends as master.
- **Fuses**: CKOUT, the clock output on CLKO, and DWEN, debugWIRE, have to be
  unprogrammed.

The ADC's temperature sensor reads the temperature that a test gives with
`Config::temperature` of `microsim::avr::atmega328p`. Without one, a conversion of
it is a fault.

<!-- hardware: ATmega328P -->
