# ATtiny48

Microchip's 8-bit tinyAVR, the ATtiny88 with half its flash and SRAM. It has 4
KB of flash, 256 bytes of SRAM and 64 bytes of EEPROM, and runs from its flash,
an ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8,
as shipped.

```rust,ignore
let u1 = microsim::part("ATtiny48-MMU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

The same as on the [ATtiny88](attiny88.md#not-modelled), which has the
peripherals of this chip.

<!-- hardware: ATtiny48 -->
