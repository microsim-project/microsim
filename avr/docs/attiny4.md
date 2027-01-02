# ATtiny4

Microchip's 8-bit tinyAVR with the reduced core, AVRrc, the ATtiny10 with half
its flash and no ADC. It has 512 bytes of flash and 32 bytes of SRAM, and runs
from its flash, an ELF or a HEX file. It starts from its RC oscillator of 8 MHz,
divided by 8, until the firmware changes the clock with CLKMSR and the prescaler
with CLKPSR.

```rust,ignore
let u1 = microsim::part("ATtiny4-TSHR")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

The same as on the [ATtiny10](attiny10.md#not-modelled), but for what it says of
the ADC, which this chip does not have.

<!-- hardware: ATtiny4 -->
