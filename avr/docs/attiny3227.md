# ATtiny3227

Microchip's 8-bit tinyAVR 2-series with 24 pins, 32 KB of flash, 3 KB of SRAM
and 256 bytes of EEPROM. It runs from its flash, an ELF or a HEX file, at up to
20 MHz from its own oscillator.

```rust,ignore
let u1 = microsim::part("ATtiny3227-MU")?
    .rails(rails)
    .fuse("FREQSEL", 1)?
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

FREQSEL has the oscillator at 16 MHz with 1, and at 20 MHz with 2, as shipped.
The main clock is a sixth of that after a reset, until the firmware changes the
prescaler.

PA0 is the UPDI pin as shipped. With RSTPINCFG at 0 it is a pin of the port, and
with 2 the RESET pin. With 3 it stays the UPDI pin, and RESET is on PB4.

The chips with 32 KB have errata that the smaller ones lack:

- Without LOWLAT, a conversion of the ADC with its amplifier starts before the
  amplifier is ready. So does one right after LOWLAT is set, if the ADC was
  configured before. Both are findings.
- CRCSCAN with a part of the flash does not work, and is a fault. A chip whose
  fuse CRCSRC asks for that is not built.
- ST or STD to an address below 64 or to SLPCTRL.CTRLA is lost right after a
  store to another of these. That is a finding.

## Not modelled

The same as on the [ATtiny1624](attiny1624.md#not-modelled), which has the
peripherals of this chip.

<!-- hardware: ATtiny3227 -->
