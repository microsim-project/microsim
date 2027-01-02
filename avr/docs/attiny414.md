# ATtiny414

Microchip's 8-bit tinyAVR 1-series with 14 pins, 4 KB of flash, 256 bytes of
SRAM and 128 bytes of EEPROM. It runs from its flash, an ELF or a HEX file, at
up to 20 MHz from its own oscillator.

```rust,ignore
let u1 = microsim::part("ATtiny414-SSN")?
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
with 2 the RESET pin.

The chip has the errata of its silicon revision. What one of them breaks is a
fault or a finding where the firmware uses it, such as the D latch of the CCL.
It is built as the newest, C, and as an older one with `.revision("A")`.

## Not modelled

The same as on the [ATtiny1614](attiny1614.md#not-modelled), but for the touch
controller, which this chip does not have.

<!-- hardware: ATtiny414 -->
