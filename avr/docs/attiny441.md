# ATtiny441

Microchip's 8-bit tinyAVR, the ATtiny841 with half its memories. It has 4 KB of
flash, 256 bytes of SRAM and 256 bytes of EEPROM, and runs from its flash, an
ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8, as
shipped.

```rust,ignore
let u1 = microsim::part("ATtiny441-SSU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

The same as on the [ATtiny841](attiny841.md#not-modelled), which has the
peripherals of this chip.

<!-- hardware: ATtiny441 -->
