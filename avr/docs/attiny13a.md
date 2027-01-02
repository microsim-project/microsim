# ATtiny13A

Microchip's 8-bit tinyAVR with 8 pins. It has 1 KB of flash, 64 bytes of SRAM
and 64 bytes of EEPROM, and runs from its flash, an ELF or a HEX file. It starts
from its RC oscillator of 9.6 MHz, divided by 8, as shipped.

```rust,ignore
let u1 = microsim::part("ATtiny13A-PU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **ADC**: a sleep mode that stops its clock during a conversion.
- **Self-programming**: a reset while a page is erased or written.
- **Fuses**: DWEN, debugWIRE, has to be unprogrammed.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::attiny13a`. Without that, reading
either and writing OSCCAL are faults.

<!-- hardware: ATtiny13A -->
