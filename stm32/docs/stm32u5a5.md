# STM32U5A5

ST's ultra-low-power STM32 with a Cortex-M33, its FPU and TrustZone, at up to
160 MHz, with a high-speed USB and accelerators for cryptography. It has 2 or 4
MB of flash and 2514 KB of SRAM, and can be of revision X or W. The parts whose
ordering code ends in Q have the SMPS. It runs from its flash, an ELF or a HEX
file.

```rust,ignore
let u1 = microsim::part("STM32U5A5ZJTQ")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

It starts from its flash with TrustZone off, as shipped. The fuse `TZEN` at 1
turns it on, and the core then starts in Secure state at the address in
`SECBOOTADD0`.

Its temperature sensor measures what the test sets through the handle `Die` of
the part: see [Testing](../../docs/testing.md#physical-quantities).

## Not modelled

The TSC and UCPD1 have no model, and firmware that touches their registers stops
with a fault. The other peripherals lack what they do on the
[STM32U585](stm32u585.md#not-modelled). It has an OTG_HS in place of the OTG_FS,
for which these are faults:

- **OTG_HS**: high speed, its DMA, split transactions, SRP, link power
  management, battery charging detection, and gating its clocks. It is a device
  or a host at full speed, and a host at low speed.

<!-- hardware: STM32U5A5 -->
