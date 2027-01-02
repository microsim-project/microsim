# ATtiny4313

Microchip's 8-bit tinyAVR with a USART, in place of an ADC, and a USI. It has 4
KB of flash, 256 bytes of SRAM and 256 bytes of EEPROM, and runs from its flash,
an ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8,
as shipped.

```rust,ignore
let u1 = microsim::part("ATtiny4313-PU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **Timer/Counter1**: the noise canceler of the input capture.
- **USART**: a write of the data register with the transmitter disabled.
- **Self-programming**: a reset while a page is erased or written.
- **PRR**: stopping the clock of the USART as a synchronous slave, and of a USI
  that is in a two-wire mode or has a clock other than the software's.
- **Signature row**: the calibration byte for 4 MHz.
- **Fuses**: CKOUT, the clock output on CLKO, and DWEN, debugWIRE, have to be
  unprogrammed.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::attiny4313`. Without that, reading
either and writing OSCCAL are faults.

<!-- hardware: ATtiny4313 -->
