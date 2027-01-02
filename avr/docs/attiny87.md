# ATtiny87

Microchip's 8-bit tinyAVR, the ATtiny167 with half its flash. It has 8 KB of
flash, 512 bytes of SRAM and 512 bytes of EEPROM, and runs from its flash, an
ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8, as
shipped.

```rust,ignore
let u1 = microsim::part("ATtiny87-MU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

The same as on the [ATtiny167](attiny167.md#not-modelled), which has the
peripherals of this chip.

<!-- hardware: ATtiny87 -->
