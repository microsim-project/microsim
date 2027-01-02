# ATtiny20

Microchip's 8-bit tinyAVR with the reduced core, AVRrc, with 12 I/O pins, an SPI
and a TWI slave. It has 2 KB of flash and 128 bytes of SRAM, and runs from its
flash, an ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided
by 8, until the firmware changes the clock with CLKMSR and the prescaler with
CLKPSR.

```rust,ignore
let u1 = microsim::part("ATtiny20-UUR")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **TWI**: a collision, and the general call address with the read bit.
- **Timer/Counter1**: the noise canceler of the input capture.
- **Comparator**: its hysteresis, and the hardware for touch sensing.
- **ADC**: the hardware for touch sensing, and a sleep mode that stops its clock
  during a conversion.
- **SPI**: SS pulled low during a byte that it sends as master, and a byte as
  slave that starts with SCK away from its idle level.
- **PRR**: stopping the clock of the TWI while it is enabled, and of the SPI as
  a slave.
- **NVMCSR and NVMCMD**: the registers that only a programmer has a use for.
- **Fuses**: CKOUT, the clock output, has to be unprogrammed.

OSCCAL and the calibration word in data memory have what a test gives with
`Config::calibration` of `microsim::avr::attiny20`. Without that, reading either
and writing OSCCAL are faults.

The ADC's temperature sensor reads the temperature that a test gives with
`Config::temperature`. Without one, a conversion of it is a fault.

<!-- hardware: ATtiny20 -->
