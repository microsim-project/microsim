# STM32U5A9

ST's ultra-low-power STM32 with a Cortex-M33, its FPU and TrustZone, at up to
160 MHz, with a high-speed USB, accelerators for cryptography and peripherals for
a display. It has 4 MB of flash and 2514 KB of SRAM, and can be of revision X or
W. The parts whose ordering code ends in Q have the SMPS. It runs from its flash,
an ELF or a HEX file.

```rust,ignore
let u1 = microsim::part("STM32U5A9NJHQ")?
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

The LTDC, the DSI, the GPU2D and its cache DCACHE2 have no model, and firmware
that touches their registers stops with a fault. What else is missing is
as on the [STM32U5A5](stm32u5a5.md#not-modelled), and for the HSPI as for its
OCTOSPIs, but for the prescaler of 0, which it has. Nor does it have:

- data on 16 lines at single transfer rate, on HyperBus, or for a memory type
  other than AP Memory's
- a read at double transfer rate without DQS, and the values of its calibration
  (CALFCR, CALMR, CALSOR, CALSIR), whose unit no document gives

Its calibration takes no time in the model.

An access through the GFXMMU takes as long as the one in the memory behind it.
Its cache changes nothing that the firmware reads. Where that of the chip would,
as without a flush before another master reads what the core wrote, the run stops
with a fault.

<!-- hardware: STM32U5A9 -->
