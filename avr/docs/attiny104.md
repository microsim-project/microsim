# ATtiny104

Microchip's 8-bit tinyAVR with the reduced core, AVRrc, with 12 I/O pins and a
USART. It has 1 KB of flash and 32 bytes of SRAM, and runs from its flash, an
ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided by 8,
until the firmware changes the clock with CLKMSR and the prescaler with CLKPSR.

```rust,ignore
let u1 = microsim::part("ATtiny104-SSNR")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **Timer/Counter0**: the noise canceler of the input capture.
- **ADC**: a sleep mode that stops its clock during a conversion.
- **USART0**: a write of the data register with the transmitter disabled.
- **PRR**: stopping the clock of the USART as a synchronous slave.
- **Self-programming**: the signature for it in CCP, and NVMCSR and NVMCMD.
- **Fuses**: CKOUT, the clock output, has to be unprogrammed.

OSCCAL and the calibration word in data memory have what a test gives with
`Config::calibration` of `microsim::avr::attiny104`. Without that, reading
either and writing OSCCAL are faults.

<!-- hardware: ATtiny104 -->
