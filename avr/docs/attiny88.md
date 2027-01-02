# ATtiny88

Microchip's 8-bit tinyAVR with 28 I/O pins, an SPI and a TWI. It has 8 KB of
flash, 512 bytes of SRAM and 64 bytes of EEPROM, and runs from its flash, an ELF
or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8, as
shipped.

```rust,ignore
let u1 = microsim::part("ATtiny88-MMU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **TWI**: losing the arbitration to another master, a START or a STOP within a
  byte, the general call address with the read bit, and being addressed while a
  START of its own waits for the bus.
- **Timer/Counter1**: the noise canceler of the input capture.
- **ADC**: a sleep mode that stops its clock during a conversion.
- **Self-programming**: a reset while a page is erased or written.
- **SPI**: SS pulled low during a byte that it sends as master, and a byte as
  slave that starts with SCK away from its idle level.
- **PRR**: stopping the clock of the TWI while it is enabled, and of the SPI as
  a slave.
- **Fuses**: CKOUT, the clock output on CLKO, and DWEN, debugWIRE, have to be
  unprogrammed.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::attiny88`. Without that, reading either
and writing OSCCAL are faults.

The ADC's temperature sensor reads the temperature that a test gives with
`Config::temperature`. Without one, a conversion of it is a fault.

<!-- hardware: ATtiny88 -->
