# ATtiny261A

Microchip's 8-bit tinyAVR, the ATtiny861A with a quarter of its memories. It has
2 KB of flash, 128 bytes of SRAM and 128 bytes of EEPROM, and runs from its
flash, an ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided
by 8, as shipped.

```rust,ignore
let u1 = microsim::part("ATtiny261A-MU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

The same as on the [ATtiny861A](attiny861a.md#not-modelled), which has the
peripherals of this chip.

<!-- hardware: ATtiny261A -->
