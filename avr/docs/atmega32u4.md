# ATmega32U4

Microchip's 8-bit megaAVR with USB, the chip of the Arduino Leonardo. It has 32
KB of flash, 2.5 KB of SRAM and 1 KB of EEPROM, and runs from its flash, an ELF
or a HEX file. The parts without RC in their ordering code start from a crystal
on XTAL1 and XTAL2, divided by 8, as shipped, so that the board needs one.

```rust,ignore
let u1 = microsim::part("ATmega32U4-AU")?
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
- **Timer/Counter1 and 3**: the noise canceler of the input capture.
- **Timer/Counter4**: the fault protection, the lock of the registers with
  TLOCK4, the enhanced mode, and COM4A and COM4B through their shadow bits in
  TCCR4C.
- **ADC**: the temperature sensor, whose voltage the datasheet does not give,
  and a sleep mode that stops its clock during a conversion.
- **Self-programming**: a reset while a page is erased or written, and writing
  the lock bits with the interrupt EE READY enabled.
- **SPI**: SS pulled low during a byte that it sends as master, and a byte as
  slave that starts with SCK away from its idle level.
- **USART1**: flow control other than in asynchronous mode, and a write of the
  data register with the transmitter disabled.
- **USB**: packets with an error.
- **PLL**: a change of its input or frequency while it runs, and a standby mode
  with it on.
- **PRR**: stopping the clock of the TWI or the USB controller while it is
  enabled, of Timer/Counter4 while it runs from the PLL, and of the USART or the
  SPI as a slave.
- **JTAG**: a rising edge on TCK with TMS low, which starts a communication.
  JTAGEN is programmed as shipped.
- **Fuses**: CKOUT, the clock output on CLKO, and OCDEN, on-chip debugging, have
  to be unprogrammed.

The regulator of the USB pads and the voltage at UCAP have no model either,
which is no fault.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::atmega32u4`. Without that, reading
either and writing OSCCAL are faults.

<!-- hardware: ATmega32U4 -->
