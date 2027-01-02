# ATmega2560

Microchip's 8-bit megaAVR with 86 I/O pins, the chip of the Arduino Mega 2560.
It has 256 KB of flash, 8 KB of SRAM and 4 KB of EEPROM, and runs from its
flash, an ELF or a HEX file. It starts from its RC oscillator of 8 MHz, divided
by 8, as shipped.

```rust,ignore
let u1 = microsim::part("ATmega2560-16AU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **TWI**: losing the arbitration to another master, a START or a STOP within a
  byte, the general call address with the read bit, and being addressed while a
  START of its own waits for the bus.
- **Timer/Counter1, 3, 4 and 5**: the noise canceler of the input capture.
- **Timer/Counter2**: a reset of its prescaler with PSRASY, and TSM, while it
  counts TOSC1, a clock on TOSC1 that changes, and power-save mode while it runs
  from the clock of the chip.
- **ADC**: a sleep mode that stops its clock during a conversion.
- **Self-programming**: a reset while a page is erased or written, and writing
  the lock bits with the interrupt EE READY enabled.
- **SPI**: SS pulled low during a byte that it sends as master, and a byte as
  slave that starts with SCK away from its idle level.
- **USARTs**: a write of the data register with the transmitter disabled.
- **PRR**: stopping the clock of the TWI while it is enabled, and of a USART or
  the SPI as a slave.
- **JTAG**: a rising edge on TCK with TMS low, which starts a communication.
  JTAGEN is programmed as shipped.
- **Fuses**: CKOUT, the clock output on CLKO, and OCDEN, on-chip debugging, have
  to be unprogrammed.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::atmega2560`. Without that, reading
either and writing OSCCAL are faults.

<!-- hardware: ATmega2560 -->
