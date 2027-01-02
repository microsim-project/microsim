# ATmega16U2

Microchip's 8-bit megaAVR with USB, the USB to serial bridge of the Arduino Uno.
It has 16 KB of flash, 512 bytes of SRAM and 512 bytes of EEPROM, and runs from
its flash, an ELF or a HEX file. It starts from a crystal on XTAL1 and XTAL2,
divided by 8, as shipped, so that the board needs one.

```rust,ignore
let u1 = microsim::part("ATmega16U2-AU")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open.

- **Timer/Counter1**: the noise canceler of the input capture.
- **Self-programming**: a reset while a page is erased or written, and writing
  the lock bits with the interrupt EE READY enabled.
- **SPI**: SS pulled low during a byte that it sends as master, and a byte as
  slave that starts with SCK away from its idle level.
- **USART1**: flow control other than in asynchronous mode, and a write of the
  data register with the transmitter disabled.
- **USB**: packets with an error, driving D+ and D- directly and reading them
  with UPOE.
- **PLL**: running from the RC oscillator, a change of its input while it runs,
  and a standby mode with it on.
- **Watchdog**: the clock dividers above 7, and the early warning's handler with
  WDE and WDIE set.
- **Signature row**: the eleventh address of the unique serial number, which has
  ten bytes.
- **PRR**: stopping the clock of the USB controller while it is enabled, and of
  the USART or the SPI as a slave.
- **Fuses**: CKOUT, the clock output on CLKO, and DWEN, debugWIRE, have to be
  unprogrammed.

The regulator of the USB pads and the voltage at UCAP have no model either,
which is no fault.

OSCCAL and the calibration byte in the signature row have what a test gives with
`Config::calibration` of `microsim::avr::atmega16u2`. Without that, reading
either and writing OSCCAL are faults.

<!-- hardware: ATmega16U2 -->
