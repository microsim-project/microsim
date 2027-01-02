# ATtiny861A

Microchip's 8-bit tinyAVR with a USI, a differential ADC, and a timer of 10 bits
with three complementary PWM outputs that can run from a PLL. It has 8 KB of
flash, 512 bytes of SRAM and 512 bytes of EEPROM, and runs from its flash, an
ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8, as
shipped.

```rust,ignore
let u1 = microsim::part("ATtiny861A-MU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **Timer/Counter1**: a change of its clock while it counts, and a sleep mode
  while it runs from the PLL.
- **Comparator**: its hysteresis.
- **ADC**: a sleep mode that stops its clock during a conversion.
- **Self-programming**: a reset while a page is erased or written.
- **PRR**: stopping the clock of Timer/Counter1 while it runs from the PLL, and
  of a USI that is in a two-wire mode or has a clock other than the software's.
- **OSCCAL**: a change while the PLL runs beside another system clock.
- **Fuses**: CKOUT, the clock output on CLKO, and DWEN, debugWIRE, have to be
  unprogrammed.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::attiny861a`. Without that, reading
either and writing OSCCAL are faults.

The ADC's temperature sensor reads the temperature that a test gives with
`Config::temperature`. Without one, a conversion of it is a fault.

<!-- hardware: ATtiny861A -->
