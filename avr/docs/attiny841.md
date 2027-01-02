# ATtiny841

Microchip's 8-bit tinyAVR with 14 pins, two USARTs, an SPI, a TWI slave and two
comparators. It has 8 KB of flash, 512 bytes of SRAM and 512 bytes of EEPROM,
and runs from its flash, an ELF or a HEX file. It starts from its RC oscillator
of 8 MHz, divided by 8, as shipped.

```rust,ignore
let u1 = microsim::part("ATtiny841-SSU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **TWI**: a collision, and the general call address with the read bit.
- **Timer/Counter1 and 2**: the noise canceler of the input capture.
- **Comparators**: their hysteresis, and their outputs on pins.
- **ADC**: a sleep mode that stops its clock during a conversion.
- **Self-programming**: a reset while a page is erased or written.
- **SPI**: SS pulled low during a byte that it sends as master, and a byte as
  slave that starts with SCK away from its idle level.
- **USARTs**: a write of the data register with the transmitter disabled.
- **PRR**: stopping the clock of the TWI while it is enabled, and of a USART or
  the SPI as a slave.
- **PHDE**: the high drive of its pins.
- **CLKCR**: the clock output, and a change from one clock source on XTAL1 to
  another.
- **OSCTCAL0A, OSCTCAL0B and OSCCAL1**: the temperature compensation of the RC
  oscillator and the calibration of the 32 kHz one.
- **Signature row**: the calibration of the 32 kHz oscillator and of the
  temperature sensor.
- **Fuses**: CKOUT, the clock output on CLKO, and DWEN, debugWIRE, have to be
  unprogrammed.

The chip is not built with fuses that ask for the brown-out detector in sampled
mode, BODACT and BODPD.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::attiny841`. Without that, reading
either and writing OSCCAL are faults.

The ADC's temperature sensor reads the temperature that a test gives with
`Config::temperature`. Without one, a conversion of it is a fault.

<!-- hardware: ATtiny841 -->
