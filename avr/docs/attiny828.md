# ATtiny828

Microchip's 8-bit tinyAVR with 28 I/O pins, all of which the ADC can read, a
USART, an SPI, a TWI slave and a boot loader section. It has 8 KB of flash, 512
bytes of SRAM and 256 bytes of EEPROM, and runs from its flash, an ELF or a HEX
file. It starts from its RC oscillator of 8 MHz, divided by 8, as shipped.

```rust,ignore
let u1 = microsim::part("ATtiny828-AU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **TWI**: a collision, and the general call address with the read bit.
- **Timer/Counter1**: the noise canceler of the input capture.
- **Comparator**: its hysteresis.
- **ADC**: a sleep mode that stops its clock during a conversion.
- **Self-programming**: a reset while a page is erased or written, and writing
  the lock bits with the interrupt EE READY enabled.
- **SPI**: SS pulled low during a byte that it sends as master, and a byte as
  slave that starts with SCK away from its idle level.
- **USART0**: a write of the data register with the transmitter disabled.
- **PRR**: stopping the clock of the TWI while it is enabled, and of the USART
  or the SPI as a slave.
- **PHDE**: the high drive of port C.
- **OSCTCAL0A, OSCTCAL0B and OSCCAL1**: the temperature compensation of the RC
  oscillator and the calibration of the 32 kHz one.
- **Signature row**: the calibration of the RC oscillator's temperature
  compensation, of the 32 kHz oscillator and of the temperature sensor.
- **Fuses**: CKOUT, the clock output on CLKO, and DWEN, debugWIRE, have to be
  unprogrammed.

The chip is not built with fuses that ask for the brown-out detector in sampled
mode, BODACT and BODPD.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::attiny828`. Without that, reading
either and writing OSCCAL are faults.

The ADC's temperature sensor reads the temperature that a test gives with
`Config::temperature`. Without one, a conversion of it is a fault.

<!-- hardware: ATtiny828 -->
