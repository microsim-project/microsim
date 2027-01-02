# ATtiny167

Microchip's 8-bit tinyAVR for cars, with a LIN controller, an SPI and a USI. It
has 16 KB of flash, 512 bytes of SRAM and 512 bytes of EEPROM, and runs from its
flash, an ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided
by 8, as shipped.

```rust,ignore
let u1 = microsim::part("ATtiny167-MU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **Timer/Counter1**: the noise canceler of the input capture.
- **Timer/Counter0**: a reset of its prescaler with PSR0, and TSM, while it
  counts TOSC1, a clock on TOSC1 that changes, and power-save mode while it runs
  from the clock of the chip.
- **ADC**: the current source, the internal reference on XREF, and a sleep mode
  that stops its clock during a conversion.
- **Self-programming**: a reset while a page is erased or written.
- **SPI**: SS pulled low during a byte that it sends as master, and a byte as
  slave that starts with SCK away from its idle level.
- **PRR**: stopping the clock of the SPI as a slave, and of a USI that is in a
  two-wire mode or has a clock other than the software's.
- **CLKCSR**: the clock output, and the watchdog's automatic reload.
- **OSCCAL**: a change, as the datasheet does not give the curve of its
  frequency.
- **Signature row**: the calibration of the temperature sensor.
- **Fuses**: CKOUT, the clock output on CLKO, and DWEN, debugWIRE, have to be
  unprogrammed.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::attiny167`. Without that, reading
either and writing OSCCAL are faults.

The ADC's temperature sensor reads the temperature that a test gives with
`Config::temperature`. Without one, a conversion of it is a fault.

<!-- hardware: ATtiny167 -->
