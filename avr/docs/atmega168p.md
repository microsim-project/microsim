# ATmega168P

Microchip's 8-bit megaAVR, the ATmega328P with half its memories. It has 16 KB
of flash, 1 KB of SRAM and 512 bytes of EEPROM, and runs from its flash, an ELF
or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8, as
shipped.

```rust,ignore
let u1 = microsim::part("ATmega168P-20PU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

The same as on the [ATmega328P](atmega328p.md#not-modelled), which has the
peripherals of this chip.

<!-- hardware: ATmega168P -->
