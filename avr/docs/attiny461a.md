# ATtiny461A

Microchip's 8-bit tinyAVR, the ATtiny861A with half its memories. It has 4 KB of
flash, 256 bytes of SRAM and 256 bytes of EEPROM, and runs from its flash, an
ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8, as
shipped.

```rust,ignore
let u1 = microsim::part("ATtiny461A-MU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

The same as on the [ATtiny861A](attiny861a.md#not-modelled), which has the
peripherals of this chip.

<!-- hardware: ATtiny461A -->
