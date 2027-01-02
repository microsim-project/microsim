# ATtiny102

Microchip's 8-bit tinyAVR with the reduced core, AVRrc, the ATtiny104 with 6 I/O
pins. It has 1 KB of flash and 32 bytes of SRAM, and runs from its flash, an ELF
or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8, until
the firmware changes the clock with CLKMSR and the prescaler with CLKPSR.

```rust,ignore
let u1 = microsim::part("ATtiny102-M7R")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

The same as on the [ATtiny104](attiny104.md#not-modelled), which has the
peripherals of this chip.

<!-- hardware: ATtiny102 -->
