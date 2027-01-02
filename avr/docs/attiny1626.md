# ATtiny1626

Microchip's 8-bit tinyAVR 2-series with 20 pins, 16 KB of flash, 2 KB of SRAM
and 256 bytes of EEPROM. It runs from its flash, an ELF or a HEX file, at up to
20 MHz from its own oscillator.

```rust,ignore
let u1 = microsim::part("ATtiny1626-SU")?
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

In the USARTs' open-drain mode TXD is driven high if DIR has it as an output,
which is an erratum of this size alone.

## Not modelled

The same as on the [ATtiny1624](attiny1624.md#not-modelled), which has the
peripherals of this chip.

<!-- hardware: ATtiny1626 -->
