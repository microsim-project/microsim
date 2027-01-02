# ATtiny10

Microchip's 8-bit tinyAVR with the reduced core, AVRrc, in a package with six
pins. It has 1 KB of flash and 32 bytes of SRAM, and runs from its flash, an ELF
or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8, until
the firmware changes the clock with CLKMSR and the prescaler with CLKPSR.

```rust,ignore
let u1 = microsim::part("ATtiny10-TSHR")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **Timer/Counter0**: the noise canceler of the input capture.
- **ADC**: a sleep mode that stops its clock during a conversion.
- **NVMCSR and NVMCMD**: the registers that only a programmer has a use for.
- **Fuses**: CKOUT, the clock output, has to be unprogrammed.

OSCCAL and the calibration word in data memory have what a test gives with
`Config::calibration` of `microsim::avr::attiny10`. Without that, reading either
and writing OSCCAL are faults.

<!-- hardware: ATtiny10 -->
